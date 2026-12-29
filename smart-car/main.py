import functools
import re

from app.database import DeviceDatabase
from app.aliyun import AliMQTT
from app.amqp import DeviceStatusSubscriber
from app.admin import admin_bp
from app.logger import setup_logging, get_logger
from app.config import settings
import flask
from werkzeug.middleware.proxy_fix import ProxyFix

setup_logging(log_file=settings.LOG_FILE, level=settings.LOG_LEVEL)
logger = get_logger("server")


def require_api_key(view):
    """业务接口鉴权：校验 X-Api-Key，未配置 API_KEY 时跳过"""
    @functools.wraps(view)
    def wrapped(*args, **kwargs):
        configured = settings.API_KEY
        if configured:
            provided = flask.request.headers.get("X-Api-Key", "")
            if provided != configured:
                logger.warning("API Key 校验失败: %s %s (IP: %s)",
                               flask.request.method, flask.request.path,
                               flask.request.remote_addr)
                return flask.jsonify({
                    "success": False,
                    "error": "无效的 API Key"
                }), 401
        return view(*args, **kwargs)
    return wrapped


class RemoteCarServer():
    def __init__(self, host='localhost', port=5001):
        logger.info("服务初始化: %s:%s", host, port)        # 数据库后端可选：DB_BACKEND=d1（Cloudflare D1）/ sqlite（本地，默认）
        backend = settings.DB_BACKEND
        if backend == "d1":
            from app.database_d1 import D1Database
            self.database = D1Database()
            logger.info("数据库后端: Cloudflare D1")
        else:
            self.database = DeviceDatabase(db_path=settings.DATABASE_PATH)
            logger.info("数据库后端: SQLite (%s)", settings.DATABASE_PATH)
        self.aliyun = AliMQTT()
        self.app = flask.Flask(__name__)
        # 反向代理（nginx/Cloudflare）后正确还原客户端真实 Host/协议，
        # 否则重定向 Location 会生成 http://127.0.0.1/... 这类内网地址并被浏览器永久缓存（308）
        self.app.wsgi_app = ProxyFix(self.app.wsgi_app, x_proto=1, x_host=1)
        # /admin 与 /admin/ 均直接命中，避免 308 永久重定向被浏览器缓存
        self.app.url_map.strict_slashes = False
        self.register_routes()

        self.subscriber = DeviceStatusSubscriber(self.database)
        if settings.AMQP_ENABLED:
            self.subscriber.start()
        else:
            logger.info("AMQP 订阅未启用（AMQP_ENABLED=false）")

        # Flask 调试器暴露 0.0.0.0 时等于向公网开放任意代码执行, 默认关闭;
        # 本地开发显式 FLASK_DEBUG=true 打开 (仅 localhost 场景使用)
        debug_mode = settings.FLASK_DEBUG
        if debug_mode and host not in ("localhost", "127.0.0.1"):
            logger.warning("FLASK_DEBUG=true 但监听 %s, 强制关闭 debug", host)
            debug_mode = False
        self.app.run(host=host, port=port, debug=debug_mode, use_reloader=False)

    def register_routes(self):
        self.app.config["CAR_DATABASE"] = self.database
        self.app.config["CAR_ALIMQTT"] = self.aliyun
        self.app.secret_key = settings.FLASK_SECRET_KEY

        self.app.route("/check_devices", methods=["GET", "POST"])(
            require_api_key(self.check_devices))
        self.app.route("/register_device", methods=["POST"])(
            require_api_key(self.register_device))
        self.app.route("/bind_device", methods=["POST"])(
            require_api_key(self.bind_device))
        self.app.route("/unbind_device", methods=["POST"])(
            require_api_key(self.unbind_device))
        self.app.route("/get_binddev", methods=["GET", "POST"])(
            require_api_key(self.get_binddev))

        self.app.register_blueprint(admin_bp)

    def register_device(self):
        try:
            data = flask.request.get_json()
            if not data:
                return flask.jsonify({
                    "success": False,
                    "error": "缺少MAC地址"
                })

            device_mac = data.get("mac")
            device_type = data.get("type")
            if device_type not in [1, 2]:
                device_type = 1
            device_name = data.get("name")

            # MAC 格式校验: 12 位十六进制 (固件端 DeviceName 即 STA MAC)。
            # 拒绝任意字符串: 防脏数据进阿里云 + 阻断经设备名注入下游展示层的攻击链
            if not isinstance(device_mac, str) or not re.fullmatch(r"[0-9A-Fa-f]{12}", device_mac):
                return flask.jsonify({
                    "success": False,
                    "error": "mac 必须为 12 位十六进制字符串"
                }), 400

            response = self.database.get_devices(device_mac)
            if response:
                self.database.update_name(device_mac, device_type, device_name)
                return flask.jsonify({
                    "success": True,
                    "data": response[0]
                }), 200

            response = self.aliyun.register_dev(
                device_mac,
                settings.ALI_IOT_INSTANCE_ID,
                settings.ALI_PRODUCT_KEY
            )
            device_id = self.database.add_device(product_key=response["ProductKey"],
                                                    device_name=response["DeviceName"],
                                                    device_secret=response["DeviceSecret"],
                                                    device_type=device_type,
                                                    name=device_name)

            if device_id > 0:
                logger.info("设备入库正常: %s (ID: %s)", device_mac, device_id)
            else:
                logger.warning("设备入库异常: %s (ID: %s)", device_mac, device_id)
            return flask.jsonify({
                    "success": True,
                    "data": {
                        "DeviceName": response["DeviceName"],
                        "DeviceSecret": response["DeviceSecret"],
                        "ProductKey": response["ProductKey"],
                    }
                }), 200

        except Exception as e:
            logger.exception("register_device 异常")
            return flask.jsonify({
                "success": False,
                "error": str(e)
            }), 400

    def get_binddev(self):
        """
        查询设备的绑定对端（固件协议，响应必须精简：设备端 HTTP 缓冲仅 256 字节）。

        请求: POST JSON {"type":1, "mac":"..", "name":".."}（固件复用注册 body）
        响应: {"success":true, "remote":"对端MAC"}  已绑定（remote 为顶层字段）
              {"success":true}                        未绑定
              {"success":false}                       设备不存在（固件会清空绑定状态）
        """
        try:
            if flask.request.method == "GET":
                device_mac = flask.request.args.get("mac")
            else:
                data = flask.request.get_json(silent=True) or {}
                device_mac = data.get("mac")

            if not device_mac:
                return flask.jsonify({
                    "success": False,
                    "error": "缺少MAC地址"
                }), 400

            result = self.database.get_binddev(device_mac)
            if result is None:
                return flask.jsonify({
                    "success": False,
                    "error": "设备不存在"
                }), 200

            resp = {"success": True}
            if result["bound"]:
                resp["remote"] = result["bound"]["mac"]
            return flask.jsonify(resp), 200

        except Exception as e:
            logger.exception("get_binddev 异常")
            return flask.jsonify({
                "success": False,
                "error": str(e)
            }), 400

    def _push_bind_sync(self, device_mac: str, peer_mac: str, bind: bool) -> int:
        """向两端设备 Pub code=800 绑定同步消息（与 admin._push_bind_sync 同协议）

        {"code":800,"data":{"bind":true/false,"mac":"对端MAC","name":"对端名称"}}
        推送失败不影响绑定结果（设备重启后会轻 get_binddev 拉取最新状态）。
        """
        if not device_mac or not peer_mac:
            return 0
        sent = 0
        for mac in (device_mac, peer_mac):
            dev = self.database.get_device_detail_by_mac(mac)
            if not dev:
                continue
            peer = self.database.get_device_detail_by_mac(
                peer_mac if mac == device_mac else device_mac)
            payload = {
                "code": 800,
                "data": {
                    "bind": bind,
                    "mac": peer["device_name"] if peer else peer_mac,
                    "name": (peer or {}).get("name", ""),
                },
            }
            topic = "joycon" if dev["type"] == 2 else "get"
            try:
                body = self.aliyun.pub_to_device(
                    iot_instance_id=settings.ALI_IOT_INSTANCE_ID,
                    product_key=dev["product_key"],
                    device_name=dev["device_name"],
                    topic_short=topic,
                    payload=payload,
                )
                if body.get("Success") is True:
                    sent += 1
                else:
                    logger.warning("800 同步推送失败 %s: %s", mac, body.get("ErrorMessage"))
            except Exception as e:
                logger.error("800 同步推送异常 %s: %s", mac, e)
        return sent

    def bind_device(self):
        try:
            data = flask.request.get_json()
            if not data:
                return flask.jsonify({
                    "success": False,
                    "error": "No device data"
                })

            device_mac = data.get("mac")
            bind_device = data.get("car")

            response = self.database.bind_device(device_mac, bind_device)
            if response:
                self._push_bind_sync(device_mac, bind_device, bind=True)
                return flask.jsonify({
                    "success": True,
                    "car": bind_device
                })
            return flask.jsonify({
                "success": False,
                "error": "设备不存在或已被绑定"
            })
        except Exception as e:
            logger.exception("bind_device 异常")
            return flask.jsonify({
                "success": False,
                "error": str(e)
            })

    def unbind_device(self):
        try:
            data = flask.request.get_json()
            if not data:
                return flask.jsonify({
                    "success": False,
                    "error": "No device data"
                })

            device_mac = data.get("mac")
            response = self.database.unbind_device(device_mac)
            if response:
                self._push_bind_sync(device_mac, response, bind=False)
            return flask.jsonify({
                "success": True,
                "car": response
            })

        except Exception as e:
            logger.exception("unbind_device 异常")
            return flask.jsonify({
                "success": False,
                "error": str(e),
            })

    def check_devices(self):
        try:
            device_list = self.database.check_devices(device_type=2)
            if len(device_list) == 0:
                return flask.jsonify({"success": True, "device_len": 0}), 200
            else:
                device_data = []
                for device in device_list:
                    device_data.append({
                        # "product_key": device.get("product_key"),
                        # "device_name": device.get("device_name"),
                        # "device_secret": device.get("device_secret")
                        "idx": device.get("id"),
                        "mac": device.get("device_name"),
                        "name": device.get("name"),
                    })

                return flask.jsonify({
                    "success": True,
                    "device_len": len(device_data),
                    "data": device_data

                }), 200
        except Exception as e:
            logger.exception("check_devices 异常")
            return flask.jsonify({
                "success": False,
                "error": str(e)
            }), 400


if __name__ == '__main__':
    server = RemoteCarServer(host="0.0.0.0", port=5001)
