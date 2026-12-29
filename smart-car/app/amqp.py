"""设备上下线订阅（阿里云 AMQP，STOMP 接入 61614/TLS）

消费组需在控制台订阅「设备状态变化通知」。
上下线消息 topic：/as/mqtt/status/{productKey}/{deviceName}，
status 取 online/offline；推送不保序，故按事件时间（utcTime）过滤迟到旧事件
（典型如断网重连时 417 踢下线消息晚于新上线到达）。
认证按官方 aksign 规范，重连时用新时间戳重签。
"""
import base64
import hashlib
import hmac
import json
import ssl
import threading
import time
from datetime import datetime, timedelta, timezone

from app.logger import get_logger
from app.config import settings

logger = get_logger("amqp")

STOMP_PORT = 61614


def _build_amqp_credentials(client_id: str):
    """按官方 aksign 规范生成用户名/密码（每次重连需用新时间戳重签）"""
    timestamp = str(int(round(time.time() * 1000)))
    username = (
        f"{client_id}|"
        f"iotInstanceId={settings.ALI_IOT_INSTANCE_ID},"
        f"authMode=aksign,"
        f"signMethod=hmacsha1,"
        f"consumerGroupId={settings.AMQP_CONSUMER_GROUP_ID},"
        f"authId={settings.ALI_ACCESS_KEY_ID},"
        f"timestamp={timestamp},"
        f"encode=base64"
        f"|"
    )
    sign_content = f"authId={settings.ALI_ACCESS_KEY_ID}&timestamp={timestamp}"
    password = base64.b64encode(
        hmac.new(settings.ALI_ACCESS_KEY_SECRET.encode(),
                 sign_content.encode(), hashlib.sha1).digest()
    ).decode()
    return username, password


class DeviceStatusSubscriber:
    """设备上下线订阅器（STOMP 后台线程，断线自动重连）"""

    RECONNECT_MIN = 2      # 初始重连等待（秒）
    RECONNECT_MAX = 60     # 重连等待上限（秒）
    STALE_DISCONNECT = 90  # 连接断开超过该秒数且未自行恢复则重启订阅器

    def __init__(self, db, client_id: str = None):
        self.db = db
        self.client_id = client_id or settings.AMQP_CLIENT_ID
        self._thread = None
        self._stop_event = threading.Event()
        # 消息去重：阿里云可能重复推送同一 messageId
        self._seen_ids = {}
        self._seen_lock = threading.Lock()
        # 乱序过滤：每设备最近一次状态消息的事件时间（如 417 踢下线晚于新上线到达）
        self._last_event_time = {}
        self._time_lock = threading.Lock()
        # 连接健康监测（守护线程用）
        self._connected_at = None   # 最近一次 on_connected 时间
        self._disconnected_at = None  # 最近一次检测到断开的时间

    # ---------------- 对外接口 ----------------

    def start(self):
        """启动订阅线程（幂等）"""
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._connected_at = None
        self._disconnected_at = None
        self._started_at = time.time()
        self._thread = threading.Thread(target=self._run, name="amqp-subscriber", daemon=True)
        self._thread.start()
        self._start_supervisor()
        logger.info("设备状态订阅线程已启动（STOMP %s:%s）",
                    settings.amqp_endpoint.split(":")[0], STOMP_PORT)

    def stop(self):
        """停止订阅线程"""
        self._stop_event.set()
        self._stop_supervisor()
        if self._thread:
            self._thread.join(timeout=5)
        logger.info("设备状态订阅线程已停止")

    # ---------------- 守护监控 ----------------

    def _start_supervisor(self):
        """启动守护线程：订阅线程死亡或连接断开过久时重建订阅器"""
        if getattr(self, "_supervisor_thread", None) and self._supervisor_thread.is_alive():
            return
        self._supervisor_stop = threading.Event()
        self._supervisor_thread = threading.Thread(
            target=self._supervise, name="amqp-supervisor", daemon=True)
        self._supervisor_thread.start()

    def _stop_supervisor(self):
        if getattr(self, "_supervisor_stop", None):
            self._supervisor_stop.set()
        if getattr(self, "_supervisor_thread", None):
            self._supervisor_thread.join(timeout=3)

    def _supervise(self):
        """每 30s 巡检：线程死了或断开超时则重建（防 STOMP 阻塞调用卡死线程）"""
        while not self._supervisor_stop.wait(30):
            try:
                if self._stop_event.is_set():
                    return  # 主动停止不干预
                thread_alive = self._thread and self._thread.is_alive()
                # 断开计时：从未连上或断开超过阈值
                disconnected_for = None
                if self._disconnected_at:
                    disconnected_for = time.time() - self._disconnected_at
                elif self._connected_at is None:
                    disconnected_for = time.time() - getattr(self, "_started_at", time.time())

                need_restart = (not thread_alive) or (
                    disconnected_for is not None and disconnected_for > self.STALE_DISCONNECT)
                if need_restart:
                    logger.warning(
                        "AMQP 守护: 订阅线程%s，断开 %.0f 秒 → 重建订阅器",
                        "存活" if thread_alive else "已死亡",
                        disconnected_for or 0)
                    self._stop_event.set()  # 让旧线程退出（若卡在阻塞调用则任其僵死）
                    if self._thread:
                        self._thread.join(timeout=3)
                    self._stop_event.clear()
                    self._connected_at = None
                    self._disconnected_at = None
                    self._started_at = time.time()
                    self._thread = threading.Thread(
                        target=self._run, name="amqp-subscriber", daemon=True)
                    self._thread.start()
            except Exception as e:
                logger.error("AMQP 守护巡检异常: %s", e)

    # ---------------- 内部实现 ----------------

    def _is_duplicate(self, message_id: str) -> bool:
        """messageId 去重（保留最近 500 条 / 10 分钟）"""
        with self._seen_lock:
            if message_id in self._seen_ids:
                return True
            self._seen_ids[message_id] = time.time()
            if len(self._seen_ids) > 500:
                cutoff = time.time() - 600
                self._seen_ids = {k: v for k, v in self._seen_ids.items() if v > cutoff}
            return False

    @staticmethod
    def _parse_event_time(data: dict):
        """解析事件时间并统一转为北京时区（优先 utcTime，北京 time 兜底），失败返回 None"""
        utc = data.get("utcTime")
        if utc:
            try:
                dt = datetime.fromisoformat(str(utc).replace("Z", "+00:00"))
                return dt.astimezone(timezone(timedelta(hours=8)))
            except ValueError:
                pass

        local = data.get("time")
        if local:
            cst = timezone(timedelta(hours=8))  # 阿里云 time 字段为北京时间
            for fmt in ("%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S"):
                try:
                    return datetime.strptime(str(local), fmt).replace(tzinfo=cst)
                except ValueError:
                    continue
        return None

    def _is_stale_event(self, device_key: str, event_time) -> bool:
        """
        乱序过滤：事件时间不晚于该设备已处理的最近时间则视为迟到旧事件。

        典型场景：设备断网未主动断开旧连接，恢复联网时云端先踢旧连接
        （offlineReasonCode=417）再接受新连接；若这条 offline 晚于新 online
        到达，不能让它把已上线的设备改回离线。
        """
        if event_time is None:
            return False  # 无事件时间，无法判断，按正常消息处理
        with self._time_lock:
            last_time = self._last_event_time.get(device_key)
            if last_time is not None and event_time <= last_time:
                return True
            self._last_event_time[device_key] = event_time
            # 防止长期运行内存增长（保留最近 2000 台设备）
            if len(self._last_event_time) > 2000:
                self._last_event_time = dict(
                    sorted(self._last_event_time.items(), key=lambda kv: kv[1], reverse=True)[:2000])
            return False

    def _handle_message(self, topic: str, payload: bytes, message_id: str) -> None:
        """解析上下线消息并更新数据库"""
        if not topic or not topic.startswith("/as/mqtt/status/"):
            return  # 只处理设备上下线状态消息

        if message_id and self._is_duplicate(message_id):
            return

        try:
            data = json.loads(payload)
        except (ValueError, TypeError):
            logger.warning("上下线消息 JSON 解析失败: %r", payload[:200])
            return

        status = data.get("status")
        product_key = data.get("productKey")
        device_name = data.get("deviceName")
        if status not in ("online", "offline") or not product_key or not device_name:
            logger.warning("上下线消息字段异常: %s", data)
            return

        # 乱序过滤：迟到旧事件（如 417 踢下线）不落地，避免覆盖新状态
        device_key = f"{product_key}/{device_name}"
        event_time = self._parse_event_time(data)
        if self._is_stale_event(device_key, event_time):
            logger.info("忽略乱序状态消息: %s %s（事件时间 %s 不晚于已处理时间，原因码 %s）",
                        device_key, status, event_time, data.get("offlineReasonCode"))
            return

        online = status == "online"
        if not online:
            # 下线原因码便于排查（427=心跳超时, 417=旧连接被新连接踢下线）
            reason = data.get("offlineReasonCode")
            logger.info("设备下线通知: %s 原因码: %s", device_key, reason)

        changed = self.db.update_online_status(product_key, device_name, online)
        if not changed:
            # 云端消息先于本地注册到达属正常场景（设备尚未入库），降级为 debug
            logger.debug("状态消息未命中本地设备: %s/%s -> %s",
                         product_key, device_name, status)

    def _run(self):
        """订阅主循环：连接失败/断开后指数退避重连（重连时重签凭证）"""
        try:
            import stomp
        except ImportError:
            logger.error("缺少 stomp.py 依赖，无法启用设备状态订阅。安装: pip install stomp.py")
            return

        host = settings.amqp_endpoint.split(":")[0]
        stop_event = self._stop_event
        subscriber = self

        class _Listener(stomp.ConnectionListener):
            def on_connected(self, frame):
                logger.info("STOMP 已连接，开始订阅设备状态消息")
                subscriber._connected_at = time.time()
                subscriber._disconnected_at = None
                # 重连成功后退避复位
                subscriber._reset_backoff()

            def on_error(self, frame):
                logger.error("STOMP 错误: %s",
                             getattr(frame, "headers", {}).get("message", frame))

            def on_disconnected(self):
                logger.warning("STOMP 连接断开")
                subscriber._disconnected_at = time.time()

            def on_message(self, frame):
                try:
                    headers = frame.headers or {}
                    # 阿里云将 topic 等元信息放 headers，消息体在 body
                    topic = headers.get("topic", "")
                    message_id = str(headers.get("messageId", ""))
                    body = frame.body
                    if isinstance(body, str):
                        # STOMP 二进制内容走 base64（username 带 encode=base64）
                        try:
                            decoded = base64.b64decode(body).decode("utf-8", "replace")
                        except Exception:
                            decoded = body
                        payload = decoded.encode("utf-8")
                    else:
                        payload = bytes(body)
                    subscriber._handle_message(topic, payload, message_id)
                except Exception as e:
                    logger.error("处理订阅消息异常: %s", e)

        while not stop_event.is_set():
            conn = None
            try:
                username, password = _build_amqp_credentials(self.client_id)
                conn = stomp.Connection([(host, STOMP_PORT)], heartbeats=(0, 300))
                conn.set_ssl(for_hosts=[(host, STOMP_PORT)], ssl_version=ssl.PROTOCOL_TLS)
                conn.set_listener("", _Listener())
                conn.connect(username, password, wait=True)
                # destination 由服务端消费组订阅决定，通配订阅
                conn.subscribe(destination="/topic/#", id=1, ack="auto")

                # 保持运行直到断开或要求停止
                while not stop_event.is_set() and conn.is_connected():
                    time.sleep(1)
            except Exception as e:
                logger.error("STOMP 连接异常: %s", e)
            finally:
                if conn is not None:
                    try:
                        conn.disconnect()
                    except Exception:
                        pass

            if stop_event.is_set():
                break
            reconnect_wait = getattr(self, "_reconnect_wait", self.RECONNECT_MIN)
            logger.info("%s 秒后重连...", reconnect_wait)
            if stop_event.wait(reconnect_wait):
                break
            self._reconnect_wait = min(reconnect_wait * 2, self.RECONNECT_MAX)

    def _reset_backoff(self):
        """连接成功后重置退避时间。

        与主循环对 _reconnect_wait 的读写跨线程无锁：最坏竞争是主循环
        恰好在重置后读到旧值多等一轮退避，无功能影响，不值得加锁。
        """
        self._reconnect_wait = self.RECONNECT_MIN
