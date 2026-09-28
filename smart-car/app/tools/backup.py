"""SQLite 数据库备份/恢复工具（手动运行）

用法：python -m app.tools.backup        # 备份（时间戳命名）
备份目录固定 backups/，库路径以 .env 的 DATABASE_PATH 为准。
仅适用于 SQLite 后端；D1 后端数据在云端，无需本地备份。
"""
import shutil
import os
import sys
from pathlib import Path
from typing import Optional
from datetime import datetime

# 允许直接以脚本方式运行：python app/tools/backup.py
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from app.config import settings, BASE_DIR
from app.logger import setup_logging, get_logger

setup_logging(level=settings.LOG_LEVEL)
logger = get_logger("backup")


class DatabaseBackup:
    """数据库备份和恢复工具"""

    def __init__(self):
        self.database_path = settings.DATABASE_PATH
        self.backup_dir = str(BASE_DIR / "backups")

        # 确保备份目录存在
        os.makedirs(self.backup_dir, exist_ok=True)
        logger.info("备份工具就绪: db=%s, dir=%s", self.database_path, self.backup_dir)

    def backup_database(self, backup_name: Optional[str] = None) -> str:
        """备份数据库，未指定文件名时自动生成带时间戳的名字"""
        if not os.path.exists(self.database_path):
            raise FileNotFoundError(f"数据库文件不存在: {self.database_path}")

        # 生成备份文件名
        if backup_name is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            backup_name = f"backup_{timestamp}.db"

        backup_path = os.path.join(self.backup_dir, backup_name)

        try:
            shutil.copy2(self.database_path, backup_path)

            # 获取文件大小
            file_size = os.path.getsize(backup_path)

            logger.info("备份完成: %s -> %s (%.2f KB)",
                        self.database_path, backup_path, file_size / 1024)

            return backup_path

        except Exception as e:
            logger.error("备份失败: %s", e)
            raise

    def recovery_database(self, backup_file: str, confirm: bool = False) -> bool:
        """从备份恢复，confirm=False 时交互确认；恢复前自动备份当前库"""
        if not os.path.dirname(backup_file):
            backup_file = os.path.join(self.backup_dir, backup_file)

        if not os.path.exists(backup_file):
            raise FileNotFoundError(f"备份文件不存在: {backup_file}")

        if not confirm:
            logger.warning("恢复将覆盖当前数据库 %s <- %s", self.database_path, backup_file)
            response = input("   确认恢复? (yes/no): ")

            if response.lower() not in ['yes', 'y']:
                logger.info("恢复操作已取消")
                return False

        temp_backup = None
        try:
            # 恢复前备份当前库，失败时可回滚
            if os.path.exists(self.database_path):
                temp_backup = os.path.join(
                    self.backup_dir, os.path.basename(self.database_path) + ".before_recovery")
                shutil.copy2(self.database_path, temp_backup)
                logger.info("已备份当前数据库到: %s", temp_backup)

            # 恢复数据库
            shutil.copy2(backup_file, self.database_path)

            logger.info("数据库恢复成功: %s -> %s", backup_file, self.database_path)

        except Exception as e:
            logger.error("恢复失败: %s", e)
            if temp_backup and os.path.exists(temp_backup):
                shutil.copy2(temp_backup, self.database_path)
                os.remove(temp_backup)
                logger.info("已回滚到恢复前状态")
            raise


if __name__ == '__main__':
    DatabaseBackup().backup_database()
