import sqlite3
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import List, Dict, Any, Optional
from contextlib import contextmanager
from queue import Queue, Empty

from app.logger import get_logger

logger = get_logger("database")

# 项目统一时区：北京时间（SQLite 自身无时区概念，时间均由应用层生成）
CST = timezone(timedelta(hours=8))


def now_cst() -> str:
    """当前北京时间字符串 'YYYY-MM-DD HH:MM:SS'（替换 SQLite 的 UTC CURRENT_TIMESTAMP）"""
    return datetime.now(CST).strftime("%Y-%m-%d %H:%M:%S")


class DeviceDatabase:
    """IoT 设备数据库管理类"""

    def __init__(self, db_path: str = "remote_car.db", pool_size: int = 10):
        self.db_path = db_path

        # 确保数据目录存在（data/xxx.db）
        parent = Path(self.db_path).parent
        if str(parent) not in ("", "."):
            parent.mkdir(parents=True, exist_ok=True)

        self.pool_size = pool_size
        self.pool = Queue(maxsize=pool_size)

        for _ in range(pool_size):
            self.pool.put(self._new_conn())

        self.init_database()

    def _new_conn(self) -> sqlite3.Connection:
        """创建池连接：check_same_thread=False 允许跨线程，timeout 为抢锁等待时间"""
        conn = sqlite3.connect(self.db_path, check_same_thread=False,
                               timeout=30, isolation_level=None)
        conn.row_factory = sqlite3.Row
        conn.execute("PRAGMA journal_mode=WAL")
        conn.execute("PRAGMA busy_timeout=30000")
        conn.execute("PRAGMA synchronous=NORMAL")
        return conn

    @contextmanager
    def connection(self):
        """
        连接上下文管理器：显式事务，异常回滚，连接必归还。

        BEGIN IMMEDIATE 在事务开始即取写锁：
        一 方面避免「先 SELECT 后 UPDATE」升级锁时通不过 busy 等待直接报 locked，
        另一方面并发写在此排队而非冲突。
        """
        conn = self.pool.get()
        try:
            conn.execute("BEGIN IMMEDIATE")
            yield conn.cursor()
            conn.commit()
        except Exception:
            conn.rollback()
            raise
        finally:
            self.pool.put(conn)

    def init_database(self):
        """初始化数据库，创建表"""
        self.conn = self._new_conn()
        cursor = self.conn.cursor()
        cursor.execute("BEGIN IMMEDIATE")

        # 创建设备信息表
        cursor.execute('''
            CREATE TABLE IF NOT EXISTS devices (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                product_key VARCHAR(50) NOT NULL,
                device_name VARCHAR(100) NOT NULL,
                device_secret VARCHAR(100) NOT NULL,
                remote VARCHAR(50) default NULL,
                name VARCHAR(100) default "DEFAULT",
                type INTEGER NOT NULL,
                status VARCHAR(20) DEFAULT 'active',
                is_online INTEGER DEFAULT 0,
                last_seen_at TIMESTAMP DEFAULT NULL,
                created_at TIMESTAMP DEFAULT NULL,
                updated_at TIMESTAMP DEFAULT NULL,
                UNIQUE(product_key, device_name)
            )
        ''')

        # 已有库升级：补充 is_online / last_seen_at 列（幂等，列已存在时忽略）
        for upgrade_sql in (
            "ALTER TABLE devices ADD COLUMN is_online INTEGER DEFAULT 0",
            "ALTER TABLE devices ADD COLUMN last_seen_at TIMESTAMP DEFAULT NULL",
        ):
            try:
                cursor.execute(upgrade_sql)
            except sqlite3.OperationalError:
                pass  # 列已存在

        # 固件表（OTA）
        cursor.execute('''
            CREATE TABLE IF NOT EXISTS firmwares (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                fw_type VARCHAR(20) NOT NULL,
                version VARCHAR(50) NOT NULL,
                filename VARCHAR(200) NOT NULL,
                r2_key VARCHAR(300) NOT NULL,
                size INTEGER DEFAULT 0,
                md5 VARCHAR(32) DEFAULT '',
                remark VARCHAR(200) DEFAULT '',
                created_at TIMESTAMP DEFAULT NULL,
                UNIQUE(r2_key)
            )
        ''')

        # OTA 下发记录表
        cursor.execute('''
            CREATE TABLE IF NOT EXISTS ota_tasks (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                firmware_id INTEGER NOT NULL,
                device_id INTEGER NOT NULL,
                status VARCHAR(20) DEFAULT 'sent',
                detail TEXT,
                created_at TIMESTAMP DEFAULT NULL
            )
        ''')

        # 管理操作审计日志表
        cursor.execute('''
            CREATE TABLE IF NOT EXISTS admin_logs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                operator VARCHAR(50) NOT NULL,
                action VARCHAR(50) NOT NULL,
                target VARCHAR(100),
                detail TEXT,
                ip VARCHAR(50),
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            )
        ''')
        cursor.execute('''
            CREATE INDEX IF NOT EXISTS idx_admin_logs_created
            ON admin_logs(created_at)
        ''')

        # 创建索引以提高查询性能
        cursor.execute('''
            CREATE INDEX IF NOT EXISTS idx_device_name
            ON devices(device_name)
        ''')

        cursor.execute('''
            CREATE INDEX IF NOT EXISTS idx_product_key
            ON devices(product_key)
        ''')

        cursor.execute('''
            CREATE INDEX IF NOT EXISTS idx_type
            ON devices(type)
        ''')

        self.conn.commit()
        self.conn.close()
        self.conn = None
        logger.info("数据库初始化完成: %s", self.db_path)

    def add_device(self, product_key: str, device_name: str, device_secret: str, device_type: int, name: str) -> int:
        """新增设备，返回插入 ID；重复插入返回 -1"""
        try:
            # name 超长截断：表定义 VARCHAR(100)，SQLite 不强制，防脏数据入库
            name = (name or "")[:100]
            with self.connection() as cursor:
                cursor.execute('''
                    INSERT INTO devices (product_key, device_name, device_secret, type, name,
                                         created_at, updated_at)
                    VALUES (?, ?, ?, ?, ?, ?, ?)
                ''', (product_key, device_name, device_secret, device_type, name,
                      now_cst(), now_cst()))
                device_id = cursor.lastrowid

            logger.info("设备已添加: %s (ID: %s)", device_name, device_id)
            return device_id

        except sqlite3.IntegrityError:
            logger.warning("设备已存在: %s", device_name)
            return -1

    def update_name(self, device_name: str, device_type, name: str):
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    UPDATE devices SET type = ?, name = ?, updated_at = ?
                    WHERE device_name = ?
                ''', (device_type, name, now_cst(), device_name))
            return True

        except Exception as e:
            logger.error("数据库更新异常: %s", e)
            raise

    def bind_device(self, device_mac, bind_mac):
        """业务绑定：双方存在且均未绑定时双向互指（防止静默覆盖已有绑定）
        判空含空字符串：与 D1 版语义一致（历史数据可能存在 ''）"""
        try:
            with self.connection() as cursor:
                cursor.execute("SELECT remote FROM devices WHERE device_name = ?", (device_mac,))
                self_row = cursor.fetchone()
                cursor.execute("SELECT remote FROM devices WHERE device_name = ?", (bind_mac,))
                bind_row = cursor.fetchone()

                # 任一设备不存在，或任一方已绑定（含空字符串视为已绑定的脏数据场景拒绝），则拒绝
                if self_row is None or bind_row is None:
                    return None
                if (self_row["remote"] or "") or (bind_row["remote"] or ""):
                    return None

                cursor.execute('''
                    UPDATE devices SET remote = ?, updated_at = ? WHERE device_name = ?
                ''', (bind_mac, now_cst(), device_mac))

                cursor.execute('''
                    UPDATE devices SET remote = ?, updated_at = ? WHERE device_name = ?
                ''', (device_mac, now_cst(), bind_mac))

            return bind_mac
        except Exception as e:
            logger.error("bind_device 异常: %s", e)
            return None

    def get_binddev(self, device_mac: str) -> Optional[Dict[str, Any]]:
        """按 MAC 查询设备的绑定对端（含名称/类型/在线状态），未绑定 bound 为 None"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT d.device_name, d.name, d.type, d.is_online,
                           r.device_name AS bound_mac, r.name AS bound_name,
                           r.type AS bound_type, r.is_online AS bound_online
                    FROM devices d
                    LEFT JOIN devices r ON d.remote = r.device_name
                    WHERE d.device_name = ?
                ''', (device_mac,))
                row = cursor.fetchone()
            if row is None:
                return None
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
        except Exception as e:
            logger.error("get_binddev 异常: %s", e)
            return None

    def unbind_device(self, device_mac):
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT remote FROM devices WHERE device_name = ?
                ''', (device_mac,))
                row = cursor.fetchone()
                if row is None:
                    return None
                unbind_mac = row["remote"]

                if unbind_mac:
                    cursor.execute('''
                        UPDATE devices SET remote = NULL, updated_at = ? WHERE device_name = ?
                    ''', (now_cst(), device_mac,))

                    cursor.execute('''
                        UPDATE devices SET remote = NULL, updated_at = ? WHERE device_name = ?
                    ''', (now_cst(), unbind_mac,))
            return unbind_mac

        except Exception as e:
            logger.error("unbind_device 异常: %s", e)
            return None

    def check_devices(self, device_type: int) -> List[Dict[str, Any]]:
        """按类型查询未绑定设备"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT * FROM devices WHERE type = ? AND remote IS NULL
                ''', (device_type, ))
                rows = cursor.fetchall()

            devices = [dict(row) for row in rows]
            logger.debug("找到 %d 个类型为 %s 的设备", len(devices), device_type)
            return devices

        except Exception as e:
            logger.error("check_devices 查询错误: %s", e)
            return []

    def get_devices(self, mac: str):
        """按 MAC 查询设备，返回阿里云三元组格式列表"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT product_key AS ProductKey,
                    device_name AS DeviceName,
                    device_secret AS DeviceSecret
                    FROM devices WHERE device_name = ?
                ''', (mac, ))
                row = cursor.fetchall()

            device = [dict(r) for r in row]
            return device
        except Exception as e:
            logger.error("get_devices 异常: %s", e)
            return None

    def update_online_status(self, product_key: str, device_name: str, online: bool) -> bool:
        """更新在线状态与 last_seen_at（由 AMQP 订阅回调驱动）"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    UPDATE devices
                    SET is_online = ?, last_seen_at = ?, updated_at = ?
                    WHERE product_key = ? AND device_name = ?
                ''', (1 if online else 0, now_cst(), now_cst(), product_key, device_name))
                changed = cursor.rowcount > 0
            if changed:
                logger.info("设备状态更新: %s/%s -> %s", product_key, device_name,
                            "上线" if online else "下线")
            return changed
        except Exception as e:
            logger.error("update_online_status 异常: %s", e)
            return False

    def add_admin_log(self, operator: str, action: str, target: str = "",
                      detail: str = "", ip: str = "") -> None:
        """记录操作审计日志（失败不影响业务）"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    INSERT INTO admin_logs (operator, action, target, detail, ip)
                    VALUES (?, ?, ?, ?, ?)
                ''', (operator, action, target, detail, ip))
        except Exception as e:
            logger.error("add_admin_log 异常: %s", e)

    def list_admin_logs(self, page: int = 1, page_size: int = 50) -> Dict[str, Any]:
        """分页查询审计日志"""
        try:
            with self.connection() as cursor:
                cursor.execute("SELECT COUNT(*) FROM admin_logs")
                total = cursor.fetchone()[0]

                offset = (max(page, 1) - 1) * page_size
                cursor.execute('''
                    SELECT * FROM admin_logs ORDER BY id DESC LIMIT ? OFFSET ?
                ''', (page_size, offset))
                rows = cursor.fetchall()

            return {"total": total, "page": page, "page_size": page_size,
                    "data": [dict(r) for r in rows]}
        except Exception as e:
            logger.error("list_admin_logs 异常: %s", e)
            return {"total": 0, "page": page, "page_size": page_size, "data": []}

    def list_devices(self, device_type: Optional[int] = None, keyword: str = "",
                     page: int = 1, page_size: int = 20) -> Dict[str, Any]:
        """分页查询设备列表，支持类型筛选与名称/MAC 模糊搜索"""
        try:
            with self.connection() as cursor:
                where, params = [], []
                if device_type in (1, 2):
                    where.append("d.type = ?")
                    params.append(device_type)
                if keyword:
                    where.append("(d.device_name LIKE ? OR d.name LIKE ?)")
                    params.extend([f"%{keyword}%", f"%{keyword}%"])
                where_sql = f"WHERE {' AND '.join(where)}" if where else ""

                cursor.execute(f"SELECT COUNT(*) FROM devices d {where_sql}", params)
                total = cursor.fetchone()[0]

                offset = (max(page, 1) - 1) * page_size
                cursor.execute(f'''
                    SELECT d.*, r.name AS remote_name
                    FROM devices d
                    LEFT JOIN devices r ON d.remote = r.device_name
                    {where_sql}
                    ORDER BY d.id DESC
                    LIMIT ? OFFSET ?
                ''', params + [page_size, offset])
                rows = cursor.fetchall()

            data = []
            for row in rows:
                d = dict(row)
                d["is_bound"] = d.get("remote") is not None
                data.append(d)
            return {"total": total, "page": page, "page_size": page_size, "data": data}
        except Exception as e:
            logger.error("list_devices 查询错误: %s", e)
            return {"total": 0, "page": page, "page_size": page_size, "data": []}

    def get_device_detail(self, device_id: int) -> Optional[Dict[str, Any]]:
        """按 ID 查询设备详情（含对端设备信息）"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT d.*, r.name AS remote_name, r.type AS remote_type
                    FROM devices d
                    LEFT JOIN devices r ON d.remote = r.device_name
                    WHERE d.id = ?
                ''', (device_id,))
                row = cursor.fetchone()
            return dict(row) if row else None
        except Exception as e:
            logger.error("get_device_detail 查询错误: %s", e)
            return None

    def get_device_detail_by_mac(self, device_name: str) -> Optional[Dict[str, Any]]:
        """按 MAC 查询设备详情（绑定同步推送用）"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT d.*, r.name AS remote_name, r.type AS remote_type
                    FROM devices d
                    LEFT JOIN devices r ON d.remote = r.device_name
                    WHERE d.device_name = ?
                ''', (device_name,))
                row = cursor.fetchone()
            return dict(row) if row else None
        except Exception as e:
            logger.error("get_device_detail_by_mac 查询错误: %s", e)
            return None

    def admin_rename_device(self, device_id: int, new_name: str) -> bool:
        """管理员修改设备显示名称"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    UPDATE devices SET name = ?, updated_at = ?
                    WHERE id = ?
                ''', (new_name, now_cst(), device_id))
                changed = cursor.rowcount > 0
            return changed
        except Exception as e:
            logger.error("admin_rename_device 错误: %s", e)
            return False

    def admin_delete_device(self, device_id: int) -> Optional[str]:
        """删除设备（先解绑对端），返回被删设备的 MAC"""
        try:
            with self.connection() as cursor:
                cursor.execute("SELECT device_name, remote FROM devices WHERE id = ?", (device_id,))
                row = cursor.fetchone()
                if row is None:
                    return None

                device_name, remote = row["device_name"], row["remote"]
                if remote:
                    # 同时清空对端设备的绑定
                    cursor.execute("UPDATE devices SET remote = NULL WHERE device_name = ?", (remote,))
                cursor.execute("DELETE FROM devices WHERE id = ?", (device_id,))
            return device_name
        except Exception as e:
            logger.error("admin_delete_device 错误: %s", e)
            return None

    def admin_bind_device(self, remote_id: int, car_id: int) -> Optional[str]:
        """按 ID 绑定：要求一端遥控器一端小车且均未绑定，返回对端 MAC"""
        try:
            with self.connection() as cursor:
                cursor.execute("SELECT id, device_name, remote, type FROM devices WHERE id IN (?, ?)",
                               (remote_id, car_id))
                rows = cursor.fetchall()
                if len(rows) != 2:
                    return None

                dev_map = {row["type"]: row for row in rows}
                remote_dev = dev_map.get(1)   # 遥控器
                car_dev = dev_map.get(2)      # 小车
                if not remote_dev or not car_dev:
                    return None
                # 判空含空字符串（与业务绑定/ D1 版一致）
                if (remote_dev["remote"] or "") or (car_dev["remote"] or ""):
                    return None

                cursor.execute("UPDATE devices SET remote = ? WHERE id = ?",
                               (car_dev["device_name"], remote_id))
                cursor.execute("UPDATE devices SET remote = ? WHERE id = ?",
                               (remote_dev["device_name"], car_id))
            return car_dev["device_name"]
        except Exception as e:
            logger.error("admin_bind_device 错误: %s", e)
            return None

    def admin_unbind_device(self, device_id: int) -> Optional[str]:
        """管理员解绑：按 ID 解除双向绑定，返回对端 MAC"""
        try:
            with self.connection() as cursor:
                cursor.execute("SELECT device_name, remote FROM devices WHERE id = ?", (device_id,))
                row = cursor.fetchone()
                if row is None:
                    return None

                device_name, remote = row["device_name"], row["remote"]
                if remote:
                    cursor.execute("UPDATE devices SET remote = NULL WHERE device_name = ?", (remote,))
                cursor.execute("UPDATE devices SET remote = NULL WHERE id = ?", (device_id,))
            return remote
        except Exception as e:
            logger.error("admin_unbind_device 错误: %s", e)
            return None

    def batch_delete_devices(self, device_ids: List[int]) -> Dict[str, Any]:
        """批量删除（单事务原子）：返回 {deleted: [(id, mac)], failed: [{id, error}]}"""
        deleted, failed = [], []
        try:
            with self.connection() as cursor:
                for device_id in device_ids:
                    cursor.execute("SELECT device_name, remote FROM devices WHERE id = ?", (device_id,))
                    row = cursor.fetchone()
                    if row is None:
                        failed.append({"id": device_id, "error": "设备不存在"})
                        continue

                    device_name, remote = row["device_name"], row["remote"]
                    if remote:
                        cursor.execute("UPDATE devices SET remote = NULL WHERE device_name = ?", (remote,))
                    cursor.execute("DELETE FROM devices WHERE id = ?", (device_id,))
                    deleted.append((device_id, device_name))
        except Exception as e:
            logger.error("batch_delete_devices 异常（事务回滚）: %s", e)
            raise
        return {"deleted": deleted, "failed": failed}

    def batch_unbind_devices(self, device_ids: List[int]) -> Dict[str, Any]:
        """批量解绑（单事务原子）：返回 {unbound: [(id, 对端MAC)], failed: [{id, error}]}"""
        unbound, failed = [], []
        try:
            with self.connection() as cursor:
                for device_id in device_ids:
                    cursor.execute("SELECT remote FROM devices WHERE id = ?", (device_id,))
                    row = cursor.fetchone()
                    if row is None:
                        failed.append({"id": device_id, "error": "设备不存在"})
                        continue

                    remote = row["remote"]
                    if remote:
                        cursor.execute("UPDATE devices SET remote = NULL WHERE device_name = ?", (remote,))
                        cursor.execute("UPDATE devices SET remote = NULL WHERE id = ?", (device_id,))
                        unbound.append((device_id, remote))
                    else:
                        failed.append({"id": device_id, "error": "未绑定"})
        except Exception as e:
            logger.error("batch_unbind_devices 异常（事务回滚）: %s", e)
            raise
        return {"unbound": unbound, "failed": failed}

    # ==================== OTA 固件管理 ====================

    def add_firmware(self, fw_type: str, version: str, filename: str,
                     r2_key: str, size: int, md5: str, remark: str = "") -> int:
        """记录固件元数据，返回插入 ID"""
        with self.connection() as cursor:
            cursor.execute('''
                INSERT INTO firmwares (fw_type, version, filename, r2_key, size, md5, remark, created_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            ''', (fw_type, version, filename, r2_key, size, md5, remark, now_cst()))
            return cursor.lastrowid

    def list_firmwares(self, fw_type: str = None) -> List[Dict[str, Any]]:
        """固件列表（新在前），可按 car/joycon 筛选"""
        with self.connection() as cursor:
            if fw_type in ("car", "joycon"):
                cursor.execute("SELECT * FROM firmwares WHERE fw_type = ? ORDER BY id DESC", (fw_type,))
            else:
                cursor.execute("SELECT * FROM firmwares ORDER BY id DESC")
            return [dict(r) for r in cursor.fetchall()]

    def get_firmware(self, firmware_id: int) -> Optional[Dict[str, Any]]:
        with self.connection() as cursor:
            cursor.execute("SELECT * FROM firmwares WHERE id = ?", (firmware_id,))
            row = cursor.fetchone()
            return dict(row) if row else None

    def delete_firmware(self, firmware_id: int) -> Optional[str]:
        """删除固件记录，返回 r2_key（供调用方删 R2 对象）"""
        with self.connection() as cursor:
            cursor.execute("SELECT r2_key FROM firmwares WHERE id = ?", (firmware_id,))
            row = cursor.fetchone()
            if row is None:
                return None
            cursor.execute("DELETE FROM firmwares WHERE id = ?", (firmware_id,))
            return row["r2_key"]

    def add_ota_task(self, firmware_id: int, device_id: int, detail: str = "") -> int:
        with self.connection() as cursor:
            cursor.execute('''
                INSERT INTO ota_tasks (firmware_id, device_id, status, detail, created_at)
                VALUES (?, ?, 'sent', ?, ?)
            ''', (firmware_id, device_id, detail, now_cst()))
            return cursor.lastrowid

    def list_ota_tasks(self, limit: int = 30) -> List[Dict[str, Any]]:
        """最近的 OTA 下发记录（联固件/设备名；含 firmware_id 供前端按固件聚合统计）"""
        with self.connection() as cursor:
            cursor.execute('''
                SELECT t.id, t.firmware_id, t.status, t.detail, t.created_at,
                       f.version AS fw_version, f.fw_type,
                       d.device_name AS device_mac, d.name AS device_name
                FROM ota_tasks t
                LEFT JOIN firmwares f ON t.firmware_id = f.id
                LEFT JOIN devices d ON t.device_id = d.id
                ORDER BY t.id DESC LIMIT ?
            ''', (limit,))
            return [dict(r) for r in cursor.fetchall()]

    def get_statistics(self) -> Dict[str, Any]:
        """设备统计（总数/遥控器/小车/已绑定/在线）"""
        try:
            with self.connection() as cursor:
                cursor.execute('''
                    SELECT
                        COUNT(*) AS total,
                        SUM(CASE WHEN type = 1 THEN 1 ELSE 0 END) AS remotes,
                        SUM(CASE WHEN type = 2 THEN 1 ELSE 0 END) AS cars,
                        SUM(CASE WHEN remote IS NOT NULL THEN 1 ELSE 0 END) AS bound,
                        SUM(CASE WHEN is_online = 1 THEN 1 ELSE 0 END) AS online
                    FROM devices
                ''')
                row = cursor.fetchone()
                return {
                    "total": row["total"] or 0,
                    "remotes": row["remotes"] or 0,
                    "cars": row["cars"] or 0,
                    "bound": row["bound"] or 0,
                    "online": row["online"] or 0,
                }
        except Exception as e:
            logger.error("get_statistics 错误: %s", e)
            return {"total": 0, "remotes": 0, "cars": 0, "bound": 0, "online": 0}

    def close(self):
        if self.conn:
            self.conn.close()
            self.conn = None
        # 归还并关闭池内全部连接
        while True:
            try:
                self.pool.get_nowait().close()
            except Empty:
                break
        logger.info("数据库已关闭")

    def __del__(self):
        """析构函数，确保连接关闭"""
        self.close()
