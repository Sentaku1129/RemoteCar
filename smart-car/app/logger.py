"""日志：控制台 + 文件（按大小轮转），业务代码用 get_logger() 替代 print"""
import logging
import os
from logging.handlers import RotatingFileHandler
from pathlib import Path

_LOG_FORMAT = "%(asctime)s [%(levelname)s] %(name)s: %(message)s"
_DATE_FORMAT = "%Y-%m-%d %H:%M:%S"

_initialized = False


def setup_logging(log_file: str = "logs/smart_car.log", level: str = None,
                  max_bytes: int = 2 * 1024 * 1024, backup_count: int = 5,
                  console: bool = True) -> None:
    """初始化根日志器（重复调用安全）"""
    global _initialized
    if _initialized:
        return

    level = (level or os.environ.get("LOG_LEVEL", "INFO")).upper()
    root = logging.getLogger()
    root.setLevel(getattr(logging, level, logging.INFO))
    formatter = logging.Formatter(_LOG_FORMAT, _DATE_FORMAT)

    # 控制台
    if console:
        console_handler = logging.StreamHandler()
        console_handler.setFormatter(formatter)
        root.addHandler(console_handler)

    # 文件输出，失败不阻塞启动
    if log_file:
        from pathlib import Path as _P
        log_file = str(_P(log_file).resolve()) if _P(log_file).is_absolute() else str(
            (_P(__file__).resolve().parent.parent / log_file))
        try:
            Path(log_file).parent.mkdir(parents=True, exist_ok=True)
            file_handler = RotatingFileHandler(log_file, maxBytes=max_bytes,
                                               backupCount=backup_count, encoding="utf-8")
            file_handler.setFormatter(formatter)
            root.addHandler(file_handler)
        except Exception as e:
            root.warning(f"日志文件初始化失败（仅用控制台输出）: {e}")

    # 降低第三方库噪音
    logging.getLogger("urllib3").setLevel(logging.WARNING)
    logging.getLogger("proton").setLevel(logging.WARNING)
    # stomp.py 连接重连时 INFO 刷屏（amqp 已自行记录关键事件）
    logging.getLogger("stomp.py").setLevel(logging.WARNING)

    _initialized = True


def get_logger(name: str) -> logging.Logger:
    """获取模块 logger（业务代码统一入口）"""
    return logging.getLogger(name)
