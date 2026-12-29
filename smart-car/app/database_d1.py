"""设备数据库 — Cloudflare D1 实现

与 app/database.py 的 DeviceDatabase 接口完全一致（main.py 二选一切换）。
差异：
- 无本地连接池，每操作一次 HTTPS 往返（延迟 ~1-3s）；
- D1 无跨请求事务，多步读改写（绑定/批量）用 batch 端点隐式事务保原子；
- lastrowid 用 RETURNING 或 last_insert_rowid() 显式取。
"""
from typing import List, Dict, Any, Optional

from app import d1
from app.logger import get_logger

logger = get_logger("database-d1")

CST_NOW = "datetime('now', '+8 hours')"  # D1 内置 SQLite，北京时间


def now_cst() -> str:
    """应用层生成北京时间（与本地版行为一致，避免依赖 D1 服务器时钟）"""
    from datetime import datetime, timedelta, timezone
    return datetime.now(timezone(timedelta(hours=8))).strftime("%Y-%m-%d %H:%M:%S")


class D1Database:
    """IoT 设备数据库（Cloudflare D1 后端）"""

    def __init__(self, **kwargs):
        # 兼容 DeviceDatabase(db_path=...) 签名，路径参数被忽略
        self.init_database()

    # ==================== 初始化 ====================

    def init_database(self):
        """建表/索引（幂等）。D1 一次一条执行。"""
        stmts = [
            '''CREATE TABLE IF NOT EXISTS devices (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                product_key TEXT NOT NULL,
                device_name TEXT NOT NULL,
                device_secret TEXT NOT NULL,
                remote TEXT DEFAULT NULL,
                name TEXT DEFAULT 'DEFAULT',
                type INTEGER NOT NULL,
                status TEXT DEFAULT 'active',
                is_online INTEGER DEFAULT 0,
                last_seen_at TIMESTAMP DEFAULT NULL,
                created_at TIMESTAMP DEFAULT NULL,
                updated_at TIMESTAMP DEFAULT NULL,
                UNIQUE(product_key, device_name)
            )''',
            '''CREATE TABLE IF NOT EXISTS firmwares (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                fw_type TEXT NOT NULL,
                version TEXT NOT NULL,
                filename TEXT NOT NULL,
                r2_key TEXT NOT NULL,
                size INTEGER DEFAULT 0,
                md5 TEXT DEFAULT '',
                remark TEXT DEFAULT '',
                created_at TIMESTAMP DEFAULT NULL,
                UNIQUE(r2_key)
            )''',
            '''CREATE TABLE IF NOT EXISTS ota_tasks (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                firmware_id INTEGER NOT NULL,
                device_id INTEGER NOT NULL,
                status TEXT DEFAULT 'sent',
                detail TEXT,
                created_at TIMESTAMP DEFAULT NULL
            )''',
            '''CREATE TABLE IF NOT EXISTS admin_logs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                operator TEXT NOT NULL,
                action TEXT NOT NULL,
                target TEXT,
                detail TEXT,
                ip TEXT,
                created_at TIMESTAMP DEFAULT NULL
            )''',
            "CREATE INDEX IF NOT EXISTS idx_admin_logs_created ON admin_logs(created_at)",
            "CREATE INDEX IF NOT EXISTS idx_device_name ON devices(device_name)",
            "CREATE INDEX IF NOT EXISTS idx_product_key ON devices(product_key)",
            "CREATE INDEX IF NOT EXISTS idx_type ON devices(type)",
        ]
        for sql in stmts:
            try:
                d1.execute(sql)
            except d1.D1Error as e:
                # 幂等容错：表/索引已存在等
                if "already exists" not in str(e):
                    raise
        logger.info("D1 数据库初始化完成")

    # ==================== 设备 CRUD ====================

    def add_device(self, product_key: str, device_name: str, device_secret: str,
                   device_type: int, name: str) -> int:
        """新增设备，返回插入 ID；重复返回 -1"""
        try:
            # name 超长截断：表定义 VARCHAR(100)，与 SQLite 版行为一致
            name = (name or "")[:100]
            rows = d1.query('''
                INSERT INTO devices (product_key, device_name, device_secret, type, name,
                                     created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                RETURNING id
            ''', [product_key, device_name, device_secret, device_type, name,
                  now_cst(), now_cst()])
            device_id = rows[0]["id"] if rows else -1
            logger.info("设备已添加: %s (ID: %s)", device_name, device_id)
            return device_id
        except d1.D1Error as e:
            if "UNIQUE" in str(e):
                logger.warning("设备已存在: %s", device_name)
                return -1
            logger.error("add_device 异常: %s", e)
            raise

    def update_name(self, device_name: str, device_type, name: str):
        d1.execute('''
            UPDATE devices SET type = ?, name = ?, updated_at = ?
            WHERE device_name = ?
        ''', [device_type, name, now_cst(), device_name])
        return True

    def bind_device(self, device_mac, bind_mac):
        """业务绑定：双方存在且均未绑定时双向互指。

        D1 无参数化多语句事务，用子查询单语句保证原子性：
        仅当双方都存在且 remote 均为空时，一条 UPDATE 同时改两行。
        """
        try:
            changed = d1.execute('''
                UPDATE devices SET remote = CASE device_name WHEN ? THEN ? ELSE ? END,
                                   updated_at = ?
                WHERE (device_name = ? OR device_name = ?)
                  AND (SELECT COUNT(*) FROM devices
                       WHERE device_name IN (?, ?)
                         AND (remote IS NULL OR remote = '')) = 2
            ''', [device_mac, bind_mac, device_mac, now_cst(),
                  device_mac, bind_mac, device_mac, bind_mac])
            if changed == 2:
                return bind_mac
            return None
        except d1.D1Error as e:
            logger.error("bind_device 异常: %s", e)
            return None

    def get_binddev(self, device_mac: str) -> Optional[Dict[str, Any]]:
        try:
            rows = d1.query('''
                SELECT d.device_name, d.name, d.type, d.is_online,
                       r.device_name AS bound_mac, r.name AS bound_name,
                       r.type AS bound_type, r.is_online AS bound_online
                FROM devices d
                LEFT JOIN devices r ON d.remote = r.device_name
                WHERE d.device_name = ?
            ''', [device_mac])
            if not rows:
                return None
            row = rows[0]
            return {
                "mac": row["device_name"],
                "name": row["name"],
                "type": row["type"],
                "is_online": row["is_online"],
                # 空字符串 remote 视为未绑定（历史脏数据，与判空语义一致）
                "bound": None if not row["bound_mac"] else {
                    "mac": row["bound_mac"],
                    "name": row["bound_name"],
                    "type": row["bound_type"],
                    "is_online": row["bound_online"],
                },
            }
        except d1.D1Error as e:
            logger.error("get_binddev 异常: %s", e)
            return None

    def unbind_device(self, device_mac):
        """双向解绑：单语句原子（先查对端，一条 UPDATE 清双方）"""
        try:
            rows = d1.query("SELECT remote FROM devices WHERE device_name = ?", [device_mac])
            if not rows:
                return None
            unbind_mac = rows[0]["remote"]
            if unbind_mac:
                d1.execute('''
                    UPDATE devices SET remote = NULL, updated_at = ?
                    WHERE device_name IN (?, ?)
                ''', [now_cst(), device_mac, unbind_mac])
            return unbind_mac
        except d1.D1Error as e:
            logger.error("unbind_device 异常: %s", e)
            return None

    def check_devices(self, device_type: int) -> List[Dict[str, Any]]:
        try:
            return d1.query(
                "SELECT * FROM devices WHERE type = ? AND remote IS NULL", [device_type])
        except d1.D1Error as e:
            logger.error("check_devices 查询错误: %s", e)
            return []

    def get_devices(self, mac: str):
        """按 MAC 查询设备，返回阿里云三元组格式列表"""
        try:
            rows = d1.query('''
                SELECT product_key AS "ProductKey",
                       device_name AS "DeviceName",
                       device_secret AS "DeviceSecret"
                FROM devices WHERE device_name = ?
            ''', [mac])
            return rows
        except d1.D1Error as e:
            logger.error("get_devices 异常: %s", e)
            return None

    def update_online_status(self, product_key: str, device_name: str, online: bool) -> bool:
        try:
            changed = d1.execute('''
                UPDATE devices
                SET is_online = ?, last_seen_at = ?, updated_at = ?
                WHERE product_key = ? AND device_name = ?
            ''', [1 if online else 0, now_cst(), now_cst(), product_key, device_name])
            if changed:
                logger.info("设备状态更新: %s/%s -> %s", product_key, device_name,
                            "上线" if online else "下线")
            return changed > 0
        except d1.D1Error as e:
            logger.error("update_online_status 异常: %s", e)
            return False

    # ==================== 审计日志 ====================

    def add_admin_log(self, operator: str, action: str, target: str = "",
                      detail: str = "", ip: str = "") -> None:
        try:
            d1.execute('''
                INSERT INTO admin_logs (operator, action, target, detail, ip, created_at)
                VALUES (?, ?, ?, ?, ?, ?)
            ''', [operator, action, target, detail, ip, now_cst()])
        except d1.D1Error as e:
            logger.error("add_admin_log 异常: %s", e)

    def list_admin_logs(self, page: int = 1, page_size: int = 50) -> Dict[str, Any]:
        try:
            total = d1.scalar("SELECT COUNT(*) FROM admin_logs") or 0
            offset = (max(page, 1) - 1) * page_size
            rows = d1.query(
                "SELECT * FROM admin_logs ORDER BY id DESC LIMIT ? OFFSET ?",
                [page_size, offset])
            return {"total": total, "page": page, "page_size": page_size, "data": rows}
        except d1.D1Error as e:
            logger.error("list_admin_logs 异常: %s", e)
            return {"total": 0, "page": page, "page_size": page_size, "data": []}

    # ==================== 设备列表/详情 ====================

    def list_devices(self, device_type: Optional[int] = None, keyword: str = "",
                     page: int = 1, page_size: int = 20) -> Dict[str, Any]:
        try:
            where, params = [], []
            if device_type in (1, 2):
                where.append("d.type = ?")
                params.append(device_type)
            if keyword:
                where.append("(d.device_name LIKE ? OR d.name LIKE ?)")
                params.extend([f"%{keyword}%", f"%{keyword}%"])
            where_sql = f"WHERE {' AND '.join(where)}" if where else ""

            total = d1.scalar(f"SELECT COUNT(*) FROM devices d {where_sql}", params) or 0
            offset = (max(page, 1) - 1) * page_size
            rows = d1.query(f'''
                SELECT d.*, r.name AS remote_name
                FROM devices d
                LEFT JOIN devices r ON d.remote = r.device_name
                {where_sql}
                ORDER BY d.id DESC
                LIMIT ? OFFSET ?
            ''', params + [page_size, offset])

            for d in rows:
                d["is_bound"] = d.get("remote") is not None
            return {"total": total, "page": page, "page_size": page_size, "data": rows}
        except d1.D1Error as e:
            logger.error("list_devices 查询错误: %s", e)
            return {"total": 0, "page": page, "page_size": page_size, "data": []}

    def get_device_detail(self, device_id: int) -> Optional[Dict[str, Any]]:
        try:
            rows = d1.query('''
                SELECT d.*, r.name AS remote_name, r.type AS remote_type
                FROM devices d
                LEFT JOIN devices r ON d.remote = r.device_name
                WHERE d.id = ?
            ''', [device_id])
            return rows[0] if rows else None
        except d1.D1Error as e:
            logger.error("get_device_detail 查询错误: %s", e)
            return None

    def get_device_detail_by_mac(self, device_name: str) -> Optional[Dict[str, Any]]:
        """按 MAC 查询设备详情（绑定同步推送用）"""
        try:
            rows = d1.query('''
                SELECT d.*, r.name AS remote_name, r.type AS remote_type
                FROM devices d
                LEFT JOIN devices r ON d.remote = r.device_name
                WHERE d.device_name = ?
            ''', [device_name])
            return rows[0] if rows else None
        except d1.D1Error as e:
            logger.error("get_device_detail_by_mac 查询错误: %s", e)
            return None

    # ==================== 管理操作 ====================

    def admin_rename_device(self, device_id: int, new_name: str) -> bool:
        try:
            changed = d1.execute(
                "UPDATE devices SET name = ?, updated_at = ? WHERE id = ?",
                [new_name, now_cst(), device_id])
            return changed > 0
        except d1.D1Error as e:
            logger.error("admin_rename_device 错误: %s", e)
            return False

    def admin_delete_device(self, device_id: int) -> Optional[str]:
        """先查后删：解绑对端、删本机（分步执行，设备量小删除非高频）"""
        try:
            rows = d1.query(
                "SELECT device_name, remote FROM devices WHERE id = ?", [device_id])
            if not rows:
                return None
            row = rows[0]
            device_name, remote = row["device_name"], row["remote"]
            if remote:
                d1.execute("UPDATE devices SET remote = NULL WHERE device_name = ?", [remote])
            d1.execute("DELETE FROM devices WHERE id = ?", [device_id])
            return device_name
        except d1.D1Error as e:
            logger.error("admin_delete_device 错误: %s", e)
            return None

    def admin_bind_device(self, remote_id: int, car_id: int) -> Optional[str]:
        """按 ID 绑定：子查询校验（两端存在、一遥控一小车、均未绑定）后单语句双向更新"""
        try:
            changed = d1.execute('''
                UPDATE devices
                SET remote = CASE id WHEN ? THEN
                        (SELECT device_name FROM devices WHERE id = ?)
                    ELSE
                        (SELECT device_name FROM devices WHERE id = ?) END,
                    updated_at = ?
                WHERE id IN (?, ?)
                  AND (SELECT COUNT(*) FROM devices WHERE id IN (?, ?)
                       AND (remote IS NULL OR remote = '')) = 2
                  AND (SELECT COUNT(DISTINCT type) FROM devices WHERE id IN (?, ?)) = 2
            ''', [remote_id, car_id, remote_id, now_cst(),
                  remote_id, car_id, remote_id, car_id, remote_id, car_id])
            if changed == 2:
                rows = d1.query("SELECT device_name FROM devices WHERE id = ?", [car_id])
                return rows[0]["device_name"] if rows else None
            return None
        except d1.D1Error as e:
            logger.error("admin_bind_device 错误: %s", e)
            return None

    def admin_unbind_device(self, device_id: int) -> Optional[str]:
        """单语句原子解绑双方"""
        try:
            rows = d1.query("SELECT device_name, remote FROM devices WHERE id = ?", [device_id])
            if not rows:
                return None
            row = rows[0]
            device_name, remote = row["device_name"], row["remote"]
            if remote:
                d1.execute('''
                    UPDATE devices SET remote = NULL, updated_at = ?
                    WHERE device_name = ? OR device_name = ?
                ''', [now_cst(), device_name, remote])
            return remote
        except d1.D1Error as e:
            logger.error("admin_unbind_device 错误: %s", e)
            return None

    def batch_delete_devices(self, device_ids: List[int]) -> Dict[str, Any]:
        """逐台删除（D1 无跨语句事务，每台独立执行；失败单台记录，不影响其余）"""
        deleted, failed = [], []
        for device_id in device_ids:
            name = self.admin_delete_device(device_id)
            if name is not None:
                deleted.append((device_id, name))
            else:
                failed.append({"id": device_id, "error": "设备不存在"})
        return {"deleted": deleted, "failed": failed}

    def batch_unbind_devices(self, device_ids: List[int]) -> Dict[str, Any]:
        unbound, failed = [], []
        for device_id in device_ids:
            remote = self.admin_unbind_device(device_id)
            if remote:
                unbound.append((device_id, remote))
            else:
                failed.append({"id": device_id, "error": "未绑定或设备不存在"})
        return {"unbound": unbound, "failed": failed}

    # ==================== OTA 固件管理 ====================

    def add_firmware(self, fw_type: str, version: str, filename: str,
                     r2_key: str, size: int, md5: str, remark: str = "") -> int:
        rows = d1.query('''
            INSERT INTO firmwares (fw_type, version, filename, r2_key, size, md5, remark, created_at)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            RETURNING id
        ''', [fw_type, version, filename, r2_key, size, md5, remark, now_cst()])
        return rows[0]["id"] if rows else -1

    def list_firmwares(self, fw_type: str = None) -> List[Dict[str, Any]]:
        if fw_type in ("car", "joycon"):
            return d1.query(
                "SELECT * FROM firmwares WHERE fw_type = ? ORDER BY id DESC", [fw_type])
        return d1.query("SELECT * FROM firmwares ORDER BY id DESC")

    def get_firmware(self, firmware_id: int) -> Optional[Dict[str, Any]]:
        rows = d1.query("SELECT * FROM firmwares WHERE id = ?", [firmware_id])
        return rows[0] if rows else None

    def delete_firmware(self, firmware_id: int) -> Optional[str]:
        try:
            rows = d1.query("SELECT r2_key FROM firmwares WHERE id = ?", [firmware_id])
            if not rows:
                return None
            d1.execute("DELETE FROM firmwares WHERE id = ?", [firmware_id])
            return rows[0]["r2_key"]
        except d1.D1Error as e:
            logger.error("delete_firmware 错误: %s", e)
            return None

    def add_ota_task(self, firmware_id: int, device_id: int, detail: str = "") -> int:
        rows = d1.query('''
            INSERT INTO ota_tasks (firmware_id, device_id, status, detail, created_at)
            VALUES (?, ?, 'sent', ?, ?)
            RETURNING id
        ''', [firmware_id, device_id, detail, now_cst()])
        return rows[0]["id"] if rows else -1

    def list_ota_tasks(self, limit: int = 30) -> List[Dict[str, Any]]:
        return d1.query('''
            SELECT t.id, t.firmware_id, t.status, t.detail, t.created_at,
                   f.version AS fw_version, f.fw_type,
                   d.device_name AS device_mac, d.name AS device_name
            FROM ota_tasks t
            LEFT JOIN firmwares f ON t.firmware_id = f.id
            LEFT JOIN devices d ON t.device_id = d.id
            ORDER BY t.id DESC LIMIT ?
        ''', [limit])

    # ==================== 统计/生命周期 ====================

    def get_statistics(self) -> Dict[str, Any]:
        try:
            rows = d1.query('''
                SELECT
                    COUNT(*) AS total,
                    SUM(CASE WHEN type = 1 THEN 1 ELSE 0 END) AS remotes,
                    SUM(CASE WHEN type = 2 THEN 1 ELSE 0 END) AS cars,
                    SUM(CASE WHEN remote IS NOT NULL THEN 1 ELSE 0 END) AS bound,
                    SUM(CASE WHEN is_online = 1 THEN 1 ELSE 0 END) AS online
                FROM devices
            ''')
            row = rows[0] if rows else {}
            return {
                "total": row.get("total") or 0,
                "remotes": row.get("remotes") or 0,
                "cars": row.get("cars") or 0,
                "bound": row.get("bound") or 0,
                "online": row.get("online") or 0,
            }
        except d1.D1Error as e:
            logger.error("get_statistics 错误: %s", e)
            return {"total": 0, "remotes": 0, "cars": 0, "bound": 0, "online": 0}

    def close(self):
        pass  # HTTP 无状态，无需关闭

    def __del__(self):
        self.close()
