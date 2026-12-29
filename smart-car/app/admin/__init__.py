"""设备管理后台：登录鉴权、设备增删改查/绑定/批量操作、审计日志"""
import functools
import secrets
import threading
import time

import flask

from app.database import DeviceDatabase
from app.aliyun import AliMQTT
from app.auth import issue_challenge, verify_challenge, verify_plain_login, RateLimited
from app.logger import get_logger
from app.config import settings

logger = get_logger("admin")

admin_bp = flask.Blueprint("admin", __name__, url_prefix="/admin",
                           template_folder="templates", static_folder="static")

# 会话存进程内存，多进程部署时需换 Redis。
# token -> (username, created_at)；过期由 _gc_sessions 清理（登录时顺带触发）
_sessions = {}
SESSION_TTL = 12 * 3600  # 会话有效期 12 小时
_sessions_lock = threading.Lock()
ADMIN_USER = settings.ADMIN_USER


def _gc_sessions() -> None:
    """清理过期会话（登录/校验时顺带触发，避免长期运行内存增长与永久有效 token）"""
    now = time.time()
    with _sessions_lock:
        stale = [t for t, (_, ts) in _sessions.items() if now - ts > SESSION_TTL]
        for t in stale:
            _sessions.pop(t, None)
    if stale:
        logger.info("清理 %d 个过期管理会话", len(stale))


def get_db() -> DeviceDatabase:
    return flask.current_app.config["CAR_DATABASE"]


def get_mqtt() -> AliMQTT:
    return flask.current_app.config["CAR_ALIMQTT"]


def client_ip() -> str:
    return flask.request.headers.get("X-Forwarded-For", flask.request.remote_addr or "")


def audit(action: str, target: str = "", detail: str = "") -> None:
    """记录当前登录用户的操作日志"""
    token = flask.session.get("admin_token")
    entry = _sessions.get(token)
    operator = entry[0] if entry else "unknown"
    try:
        get_db().add_admin_log(operator=operator, action=action,
                               target=target, detail=detail, ip=client_ip())
    except Exception as e:
        logger.error("审计日志写入失败: %s", e)


def login_required(view):
    """登录校验：API 返回 401，页面重定向登录；顺带触发过期会话清理"""
    @functools.wraps(view)
    def wrapped(*args, **kwargs):
        _gc_sessions()
        token = flask.session.get("admin_token")
        entry = _sessions.get(token) if token else None
        if entry is None:
            if flask.request.path.startswith("/admin/api/"):
                return flask.jsonify({"success": False, "error": "未登录或会话已过期"}), 401
            return flask.redirect(flask.url_for("admin.login_page", next=flask.request.path))
        # 刷新滑动过期时间（活跃会话不被中途踢出）
        with _sessions_lock:
            _sessions[token] = (entry[0], time.time())
        return view(*args, **kwargs)
    return wrapped


def _create_session(username: str) -> None:
    _gc_sessions()
    token = secrets.token_hex(32)
    with _sessions_lock:
        _sessions[token] = (username, time.time())
    flask.session["admin_token"] = token
    flask.session["admin_user"] = username
    flask.session.permanent = True


@admin_bp.route("/login", methods=["GET"])
def login_page():
    token = flask.session.get("admin_token")
    if token and token in _sessions:
        return flask.redirect(flask.url_for("admin.dashboard"))
    return flask.render_template("login.html", error=None)

@admin_bp.route("/login", methods=["POST"])
def login_submit():
    """表单登录（降级路径：挑战响应失败/不支持 JS 时使用）"""
    username = flask.request.form.get("username", "")
    password = flask.request.form.get("password", "")

    if verify_plain_login(username, password):
        _create_session(username)
        audit("login", target=username, detail="表单登录")
        target = flask.request.args.get("next") or flask.url_for("admin.dashboard")
        if not target.startswith("/"):
            target = flask.url_for("admin.dashboard")
        return flask.redirect(target)

    logger.warning("表单登录失败: %s (IP: %s)", username, client_ip())
    return flask.render_template("login.html", error="用户名或密码错误"), 401


@admin_bp.route("/logout")
def logout():
    token = flask.session.get("admin_token")
    if token:
        with _sessions_lock:
            _sessions.pop(token, None)
    flask.session.clear()
    return flask.redirect(flask.url_for("admin.login_page"))


@admin_bp.route("/")
@login_required
def dashboard():
    stats = get_db().get_statistics()
    recent_logs = get_db().list_admin_logs(page=1, page_size=5)["data"]
    return flask.render_template("dashboard.html", stats=stats, recent_logs=recent_logs)


@admin_bp.route("/devices")
@login_required
def devices_page():
    return flask.render_template("devices.html")


@admin_bp.route("/devices/<int:device_id>")
@login_required
def device_detail_page(device_id: int):
    device = get_db().get_device_detail(device_id)
    if not device:
        flask.abort(404)
    return flask.render_template("device_detail.html", device=device)


@admin_bp.route("/logs")
@login_required
def logs_page():
    return flask.render_template("logs.html")


@admin_bp.route("/firmware")
@login_required
def firmware_page():
    return flask.render_template("firmware.html")


@admin_bp.route("/api/auth-challenge", methods=["GET"])
def api_auth_challenge():
    """发放登录挑战（salt+nonce）；带 IP 限速防无成本刷接口"""
    username = flask.request.args.get("username", "")
    if not username:
        return flask.jsonify({"success": False, "error": "缺少 username"}), 400
    try:
        return flask.jsonify({"success": True, **issue_challenge(username, client_ip())})
    except RateLimited as e:
        return flask.jsonify({"success": False, "error": str(e)}), 429


@admin_bp.route("/api/login", methods=["POST"])
def api_login():
    """JSON 登录：优先挑战-响应（nonce+digest），兼容明文 password（不建议）"""
    data = flask.request.get_json(silent=True) or {}

    nonce, digest_hex = data.get("nonce"), data.get("digest")
    if nonce and digest_hex:
        username = data.get("username", "")
        if secrets.compare_digest(username, ADMIN_USER) and verify_challenge(username, nonce, digest_hex):
            _create_session(username)
            audit("login", target=username, detail="挑战响应登录")
            return flask.jsonify({"success": True})
        logger.warning("挑战响应登录失败: %s (IP: %s)", username, client_ip())
        return flask.jsonify({"success": False, "error": "用户名或密码错误"}), 401

    # 兼容明文登录
    username, password = data.get("username", ""), data.get("password", "")
    if verify_plain_login(username, password):
        _create_session(username)
        audit("login", target=username, detail="明文API登录")
        return flask.jsonify({"success": True})
    return flask.jsonify({"success": False, "error": "用户名或密码错误"}), 401


@admin_bp.route("/api/devices")
@login_required
def api_list_devices():
    """设备列表：类型筛选/关键字搜索/分页"""
    device_type = flask.request.args.get("type")
    keyword = flask.request.args.get("keyword", "").strip()
    try:
        page = max(int(flask.request.args.get("page", 1)), 1)
        page_size = min(max(int(flask.request.args.get("page_size", 20)), 1), 100)
    except ValueError:
        page, page_size = 1, 20

    device_type = int(device_type) if device_type in ("1", "2") else None
    result = get_db().list_devices(device_type=device_type, keyword=keyword,
                                   page=page, page_size=page_size)

    for d in result["data"]:  # 列表不返回密钥
        d.pop("device_secret", None)
    return flask.jsonify({"success": True, **result})


@admin_bp.route("/api/devices/<int:device_id>")
@login_required
def api_device_detail(device_id: int):
    device = get_db().get_device_detail(device_id)
    if not device:
        return flask.jsonify({"success": False, "error": "设备不存在"}), 404
    return flask.jsonify({"success": True, "data": device})


@admin_bp.route("/api/devices/<int:device_id>/rename", methods=["POST"])
@login_required
def api_rename_device(device_id: int):
    data = flask.request.get_json(silent=True) or {}
    new_name = (data.get("name") or "").strip()
    if not new_name or len(new_name) > 15:
        return flask.jsonify({"success": False, "error": "名称不能为空且不超过15个字符"}), 400

    if not get_db().admin_rename_device(device_id, new_name):
        return flask.jsonify({"success": False, "error": "设备不存在或更新失败"}), 404
    audit("rename", target=str(device_id), detail=f"新名称: {new_name}")
    return flask.jsonify({"success": True, "name": new_name})


@admin_bp.route("/api/devices/<int:device_id>/unbind", methods=["POST"])
@login_required
def api_unbind_device(device_id: int):
    db = get_db()
    device = db.get_device_detail(device_id)
    result = db.admin_unbind_device(device_id)
    if result is None:
        return flask.jsonify({"success": False, "error": "设备不存在或未绑定"}), 404
    # code=800 绑定同步：通知双方设备实时解绑（免重启生效）
    pushed = _push_bind_sync(device, result, bind=False)
    audit("unbind", target=str(device_id), detail=f"对端: {result}, 同步推送: {pushed}")
    return flask.jsonify({"success": True, "remote": result, "pushed": pushed})


@admin_bp.route("/api/devices/bind", methods=["POST"])
@login_required
def api_bind_device():
    """按设备 ID 绑定遥控器与小车"""
    data = flask.request.get_json(silent=True) or {}
    remote_id = data.get("remote_id")
    car_id = data.get("car_id")
    if not remote_id or not car_id or remote_id == car_id:
        return flask.jsonify({"success": False, "error": "请提供遥控器ID和小车ID"}), 400

    db = get_db()
    result = db.admin_bind_device(int(remote_id), int(car_id))
    if result is None:
        return flask.jsonify({"success": False, "error": "设备不存在、类型不匹配或已被绑定"}), 400
    # code=800 绑定同步：通知双方设备实时建立绑定
    remote_dev = db.get_device_detail(int(remote_id))
    car_mac = db.get_device_detail(int(car_id))["device_name"] if db.get_device_detail(int(car_id)) else result
    pushed = _push_bind_sync(remote_dev, car_mac, bind=True)
    audit("bind", target=f"{remote_id}+{car_id}", detail=f"小车: {result}, 同步推送: {pushed}")
    return flask.jsonify({"success": True, "car": result, "pushed": pushed})


def _parse_id_list(data: dict, limit: int = 100):
    """解析并校验批量操作的 ID 列表"""
    ids = data.get("ids") or []
    if not isinstance(ids, list) or not ids:
        return None, ("请提供设备ID列表 ids", 400)
    if len(ids) > limit:
        return None, (f"单次批量操作不超过 {limit} 台", 400)
    try:
        ids = [int(i) for i in ids]
    except (TypeError, ValueError):
        return None, ("ID 列表包含非法值", 400)
    return ids, None


@admin_bp.route("/api/devices/batch-delete", methods=["POST"])
@login_required
def api_batch_delete_devices():
    """批量删除：本地单事务，云端逐台尝试（失败不回滚本地）"""
    data = flask.request.get_json(silent=True) or {}
    ids, err = _parse_id_list(data)
    if err:
        return flask.jsonify({"success": False, "error": err[0]}), err[1]

    db = get_db()
    cloud_targets = {}  # 预取三元组供云端删除
    for device_id in ids:
        device = db.get_device_detail(device_id)
        if device:
            cloud_targets[device_id] = (device["product_key"], device["device_name"])

    try:
        result = db.batch_delete_devices(ids)
    except Exception as e:
        logger.exception("批量删除事务失败")
        return flask.jsonify({"success": False, "error": f"批量删除失败（已回滚）: {e}"}), 500

    # 逐台尝试删除云端（失败仅记录，不回滚本地）
    cloud_results = []
    mqtt = get_mqtt()
    for device_id, mac in result["deleted"]:
        pk_dn = cloud_targets.get(device_id)
        cloud_ok, cloud_err = False, None
        if pk_dn:
            try:
                cloud_ok = mqtt.delete_dev(iot_instance_id=settings.ALI_IOT_INSTANCE_ID,
                                           product_key=pk_dn[0], device_name=mac)
            except Exception as e:
                cloud_err = str(e)
        cloud_results.append({"id": device_id, "mac": mac,
                              "cloud_deleted": cloud_ok, "cloud_error": cloud_err})

    audit("batch_delete", target=f"{len(result['deleted'])}台",
          detail=f"成功 {len(result['deleted'])}，失败 {len(result['failed'])}，"
                 f"云端删除 {sum(1 for c in cloud_results if c['cloud_deleted'])}")
    return flask.jsonify({
        "success": True,
        "deleted_count": len(result["deleted"]),
        "failed": result["failed"],
        "cloud": cloud_results,
    })


@admin_bp.route("/api/devices/batch-unbind", methods=["POST"])
@login_required
def api_batch_unbind_devices():
    """批量解绑（单事务原子执行）"""
    data = flask.request.get_json(silent=True) or {}
    ids, err = _parse_id_list(data)
    if err:
        return flask.jsonify({"success": False, "error": err[0]}), err[1]

    try:
        result = get_db().batch_unbind_devices(ids)
    except Exception as e:
        logger.exception("批量解绑事务失败")
        return flask.jsonify({"success": False, "error": f"批量解绑失败（已回滚）: {e}"}), 500

    # code=800 绑定同步：逐台通知设备实时解绑（失败不影响结果）
    pushed = 0
    for device_id, peer_mac in result["unbound"]:
        dev = get_db().get_device_detail(device_id)
        if dev:
            pushed += _push_bind_sync(dev, peer_mac, bind=False)

    audit("batch_unbind", target=f"{len(result['unbound'])}台",
          detail=f"成功 {len(result['unbound'])}，失败 {len(result['failed'])}，推送 {pushed}")
    return flask.jsonify({
        "success": True,
        "unbound_count": len(result["unbound"]),
        "unbound": [{"id": i, "remote": r} for i, r in result["unbound"]],
        "failed": result["failed"],
        "pushed": pushed,
    })


@admin_bp.route("/api/devices/<int:device_id>", methods=["DELETE"])
@login_required
def api_delete_device(device_id: int):
    """删除设备：先解绑并删本地库，再尝试删除云端设备"""
    db = get_db()
    device = db.get_device_detail(device_id)
    if not device:
        return flask.jsonify({"success": False, "error": "设备不存在"}), 404

    deleted_mac = db.admin_delete_device(device_id)
    if deleted_mac is None:
        return flask.jsonify({"success": False, "error": "删除失败"}), 500

    # 尝试同步删除云端设备（失败不阻塞，本地已删，云端可手动清理）
    cloud_deleted = False
    cloud_error = None
    try:
        cloud_deleted = get_mqtt().delete_dev(
            iot_instance_id=settings.ALI_IOT_INSTANCE_ID,
            product_key=device["product_key"],
            device_name=deleted_mac
        )
    except Exception as e:
        cloud_error = str(e)

    audit("delete", target=deleted_mac,
          detail=f"ID: {device_id}, 云端删除: {'成功' if cloud_deleted else '失败'}")
    return flask.jsonify({
        "success": True,
        "mac": deleted_mac,
        "cloud_deleted": cloud_deleted,
        "cloud_error": cloud_error,
    })


@admin_bp.route("/api/devices/<int:device_id>/cloud_status")
@login_required
def api_cloud_status(device_id: int):
    """查询设备在阿里云的在线状态（实时查询，本地 is_online 由 AMQP 订阅维护）"""
    device = get_db().get_device_detail(device_id)
    if not device:
        return flask.jsonify({"success": False, "error": "设备不存在"}), 404

    try:
        status = get_mqtt().query_device_status(
            iot_instance_id=settings.ALI_IOT_INSTANCE_ID,
            product_key=device["product_key"],
            device_name=device["device_name"]
        )
        # 云端查询结果同步回本地缓存
        if status in ("ONLINE", "OFFLINE"):
            get_db().update_online_status(device["product_key"], device["device_name"],
                                          status == "ONLINE")
        return flask.jsonify({"success": True, "status": status})
    except Exception as e:
        return flask.jsonify({"success": False, "error": str(e)}), 500


@admin_bp.route("/api/statistics")
@login_required
def api_statistics():
    return flask.jsonify({"success": True, "data": get_db().get_statistics()})


@admin_bp.route("/api/logs")
@login_required
def api_logs():
    """操作审计日志列表（分页）"""
    try:
        page = max(int(flask.request.args.get("page", 1)), 1)
        page_size = min(max(int(flask.request.args.get("page_size", 50)), 1), 200)
    except ValueError:
        page, page_size = 1, 50
    result = get_db().list_admin_logs(page=page, page_size=page_size)
    return flask.jsonify({"success": True, **result})


# ==================== OTA 固件管理 ====================

@admin_bp.route("/api/firmwares", methods=["GET"])
@login_required
def api_list_firmwares():
    fw_type = flask.request.args.get("type")
    return flask.jsonify({"success": True, "data": get_db().list_firmwares(fw_type)})


@admin_bp.route("/api/firmwares/upload", methods=["POST"])
@login_required
def api_upload_firmware():
    """上传固件到 R2 并登记元数据。表单字段：file, version, type(car/joycon), remark"""
    import hashlib
    from app import r2

    f = flask.request.files.get("file")
    version = (flask.request.form.get("version") or "").strip()
    fw_type = (flask.request.form.get("type") or "").strip()
    remark = (flask.request.form.get("remark") or "").strip()[:200]

    if not f or not f.filename:
        return flask.jsonify({"success": False, "error": "缺少文件"}), 400
    if not version or fw_type not in ("car", "joycon"):
        return flask.jsonify({"success": False, "error": "需要 version 和 type(car/joycon)"}), 400
    if not f.filename.endswith(".bin"):
        return flask.jsonify({"success": False, "error": "仅支持 .bin 固件文件"}), 400

    content = f.read()
    if len(content) > 4 * 1024 * 1024:
        return flask.jsonify({"success": False, "error": "固件超过 4MB（分区上限 1.5MB，请检查）"}), 400

    key = r2.object_key(fw_type)
    md5 = hashlib.md5(content).hexdigest()
    try:
        r2.upload(key, content)
    except r2.R2Error as e:
        return flask.jsonify({"success": False, "error": f"R2 上传失败: {e}"}), 500

    fw_id = get_db().add_firmware(fw_type, version, f.filename, key, len(content), md5, remark)
    audit("fw_upload", target=key, detail=f"v{version} {len(content)}B md5={md5[:8]}")
    return flask.jsonify({"success": True, "id": fw_id, "key": key, "size": len(content), "md5": md5})


@admin_bp.route("/api/firmwares/<int:firmware_id>", methods=["DELETE"])
@login_required
def api_delete_firmware(firmware_id: int):
    from app import r2
    key = get_db().delete_firmware(firmware_id)
    if key is None:
        return flask.jsonify({"success": False, "error": "固件不存在"}), 404
    try:
        r2.delete(key)
    except r2.R2Error as e:
        logger.warning("R2 对象删除失败（记录已删）: %s", e)
    audit("fw_delete", target=key)
    return flask.jsonify({"success": True})


def _push_bind_sync(device: dict, peer_mac: str, bind: bool) -> int:
    """问两端设备 Pub code=800 绑定同步消息，返回成功台数。

    消息格式（与固件 case 800 对齐）:
      {"code":800,"data":{"bind":true/false,"mac":"对端MAC","name":"对端名称"}}
    小车发 user/joycon，遥控器发 user/get。
    """
    if not device or not peer_mac:
        return 0
    db = get_db()
    peer_dev = db.get_device_detail_by_mac(peer_mac)
    payload = {"code": 800, "data": {
        "bind": bind,
        "mac": peer_mac,
        "name": (peer_dev or {}).get("name", ""),
    }}

    sent = 0
    targets = [device]
    if peer_dev:
        targets.append(peer_dev)
    for dev in targets:
        topic = "joycon" if dev["type"] == 2 else "get"
        try:
            body = get_mqtt().pub_to_device(
                iot_instance_id=settings.ALI_IOT_INSTANCE_ID,
                product_key=dev["product_key"],
                device_name=dev["device_name"],
                topic_short=topic,
                payload=payload,
            )
            if body.get("Success") is True:
                sent += 1
            else:
                logger.warning("绑定同步推送失败 %s: %s", dev["device_name"],
                               body.get("ErrorMessage"))
        except Exception as e:
            logger.error("绑定同步推送异常 %s: %s", dev.get("device_name"), e)
    return sent


@admin_bp.route("/api/ota/send", methods=["POST"])
@login_required
def api_ota_send():
    """
    向设备下发 OTA：code=600 + url（固件公开下载地址）。
    body: {"firmware_id": 1, "device_ids": [1,2]}
    小车发 user/joycon，遥控器发 user/get（与各自订阅一致）。
    """
    from app import r2

    data = flask.request.get_json(silent=True) or {}
    firmware_id = data.get("firmware_id")
    device_ids = data.get("device_ids") or []
    if not firmware_id or not isinstance(device_ids, list) or not device_ids:
        return flask.jsonify({"success": False, "error": "需要 firmware_id 和 device_ids"}), 400
    if len(device_ids) > 50:
        return flask.jsonify({"success": False, "error": "单次不超过 50 台"}), 400

    db = get_db()
    fw = db.get_firmware(int(firmware_id))
    if not fw:
        return flask.jsonify({"success": False, "error": "固件不存在"}), 404

    try:
        url = r2.public_url(fw["r2_key"])
    except r2.R2Error as e:
        return flask.jsonify({"success": False, "error": str(e)}), 500

    # 设备端约定：扁平结构 {"code":600,"url":"..."}（固件解析简单，256 字节缓冲友好）
    payload = {"code": 600, "url": url}
    results = []
    for did in device_ids:
        device = db.get_device_detail(int(did))
        if not device:
            results.append({"id": did, "ok": False, "error": "设备不存在"})
            continue
        # 小车订阅 user/joycon；遥控器订阅 user/get
        topic = "joycon" if device["type"] == 2 else "get"
        body = get_mqtt().pub_to_device(
            iot_instance_id=settings.ALI_IOT_INSTANCE_ID,
            product_key=device["product_key"],
            device_name=device["device_name"],
            topic_short=topic,
            payload=payload,
        )
        ok = body.get("Success") is True
        db.add_ota_task(fw["id"], device["id"], "" if ok else body.get("ErrorMessage", ""))
        results.append({"id": did, "mac": device["device_name"], "ok": ok,
                        "error": None if ok else body.get("ErrorMessage")})

    sent = sum(1 for r in results if r["ok"])
    audit("ota_send", target=fw["r2_key"],
          detail=f"v{fw['version']} → {sent}/{len(results)} 台")
    return flask.jsonify({"success": True, "sent": sent, "total": len(results), "results": results})


@admin_bp.route("/api/ota/tasks")
@login_required
def api_ota_tasks():
    return flask.jsonify({"success": True, "data": get_db().list_ota_tasks()})
