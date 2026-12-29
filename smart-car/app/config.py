"""配置：从环境变量读取，自动加载项目根 .env（优先级：环境变量 > .env > 默认值）"""
import os
from pathlib import Path

# 项目根目录，所有相对路径锚定于此
BASE_DIR = Path(__file__).resolve().parent.parent


def _load_dotenv(dotenv_path: str = None, override: bool = False) -> None:
    """简易 .env 加载器：仅支持 KEY=VALUE，并忽略 # 注释行"""
    path = Path(dotenv_path) if dotenv_path else BASE_DIR / ".env"
    if not path.is_file():
        return

    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, value = line.partition("=")
        key, value = key.strip(), value.strip().strip('"').strip("'")
        if key and (override or key not in os.environ):
            os.environ[key] = value


# 启动时加载 .env（进程环境变量优先）
_load_dotenv()


class Settings:
    """配置集合，导入时固化"""

    ALI_ACCESS_KEY_ID: str = os.environ.get("ALI_ACCESS_KEY_ID", "")
    ALI_ACCESS_KEY_SECRET: str = os.environ.get("ALI_ACCESS_KEY_SECRET", "")
    ALI_IOT_INSTANCE_ID: str = os.environ.get("ALI_IOT_INSTANCE_ID", "")
    ALI_PRODUCT_KEY: str = os.environ.get("ALI_PRODUCT_KEY", "")
    ALI_IOT_ENDPOINT: str = os.environ.get("ALI_IOT_ENDPOINT", "iot.cn-shanghai.aliyuncs.com")

    DEFAULT_GROUP_ID: str = os.environ.get("DEFAULT_GROUP_ID", "DEFAULT_GROUP")
    AMQP_CLIENT_ID: str = os.environ.get("AMQP_CLIENT_ID", "ali_amqp_client")

    ADMIN_USER: str = os.environ.get("ADMIN_USER", "admin")
    # 支持 ADMIN_PASSWORD_HASH（pbkdf2_sha256$iterations$salt$hash，优先）与明文 ADMIN_PASSWORD（兼容旧配置）
    ADMIN_PASSWORD_HASH: str = os.environ.get("ADMIN_PASSWORD_HASH", "")
    ADMIN_PASSWORD: str = os.environ.get("ADMIN_PASSWORD", "")
    FLASK_SECRET_KEY: str = os.environ.get("FLASK_SECRET_KEY", "smart-car-admin-secret-change-me")
    # 本地开发调试开关: 仅监听 localhost 时生效, 见 main.py
    FLASK_DEBUG: bool = os.environ.get("FLASK_DEBUG", "false").lower() in ("1", "true", "yes")

    # 业务接口 X-Api-Key 鉴权，留空则不启用
    API_KEY: str = os.environ.get("API_KEY", "")

    # 消费组需在控制台订阅「设备状态变化通知」
    AMQP_CONSUMER_GROUP_ID: str = os.environ.get("AMQP_CONSUMER_GROUP_ID", "DEFAULT_GROUP")
    AMQP_ENABLED: bool = os.environ.get("AMQP_ENABLED", "true").lower() in ("1", "true", "yes")
    # 企业版实例接入点自动拼接为 {instanceId}.iot-amqp.{region}.aliyuncs.com:5671
    AMQP_HOST: str = os.environ.get("AMQP_HOST", "")

    # Cloudflare D1 (app/d1.py)
    CF_ACCOUNT_ID: str = os.environ.get("CF_ACCOUNT_ID", "")
    CF_D1_DATABASE_ID: str = os.environ.get("CF_D1_DATABASE_ID", "")
    CF_D1_DATABASE_NAME: str = os.environ.get("CF_D1_DATABASE_NAME", "")
    # Cloudflare D1 HTTP API Token (建议仅授予 D1 读写权限)
    CF_API_TOKEN: str = os.environ.get("CF_API_TOKEN", "")

    # Cloudflare R2 (app/r2.py)
    R2_ACCESS_KEY_ID: str = os.environ.get("R2_ACCESS_KEY_ID", "")
    R2_SECRET_ACCESS_KEY: str = os.environ.get("R2_SECRET_ACCESS_KEY", "")
    R2_BUCKET: str = os.environ.get("R2_BUCKET", "smartcar")
    R2_PUBLIC_URL: str = os.environ.get("R2_PUBLIC_URL", "")

    DATABASE_PATH: str = os.environ.get("DATABASE_PATH", str(BASE_DIR / "data" / "remote_car.db"))
    # 数据库后端: sqlite(默认) / d1(Cloudflare D1, 见 main.py)
    DB_BACKEND: str = os.environ.get("DB_BACKEND", "sqlite").lower()
    LOG_LEVEL: str = os.environ.get("LOG_LEVEL", "INFO")
    LOG_FILE: str = os.environ.get("LOG_FILE", str(BASE_DIR / "logs" / "smart_car.log"))

    @staticmethod
    def _anchor(path_value: str) -> str:
        """相对路径锚定到项目根，保证从任意目录启动均正确"""
        p = Path(path_value)
        return path_value if p.is_absolute() else str(BASE_DIR / p)

    def validate(self, required_keys=("ALI_ACCESS_KEY_ID", "ALI_ACCESS_KEY_SECRET",
                                      "ALI_IOT_INSTANCE_ID", "ALI_PRODUCT_KEY")) -> None:
        """校验关键配置是否已配置，缺失时给出明确报错"""
        missing = [k for k in required_keys if not getattr(self, k)]
        if missing:
            raise RuntimeError(
                f"缺少必需配置项: {', '.join(missing)}。"
                f"请复制 .env.example 为 .env 并填写，或通过环境变量设置。"
            )

        # 管理员凭证：哈希与明文至少要有一个
        if not self.ADMIN_PASSWORD_HASH and not self.ADMIN_PASSWORD:
            raise RuntimeError(
                "管理后台凭证缺失：请在 .env 中配置 ADMIN_PASSWORD_HASH（推荐）或 ADMIN_PASSWORD。"
            )

    @property
    def amqp_endpoint(self) -> str:
        """AMQP 接入点：企业版实例带 {instanceId} 前缀，5671 端口（AMQP 1.0 over TLS）"""
        if self.AMQP_HOST:
            return self.AMQP_HOST
        region = self.ALI_IOT_ENDPOINT.replace("iot.", "").replace(".aliyuncs.com", "")
        return f"{self.ALI_IOT_INSTANCE_ID}.iot-amqp.{region}.aliyuncs.com:5671"


settings = Settings()
settings.DATABASE_PATH = Settings._anchor(settings.DATABASE_PATH)
settings.LOG_FILE = Settings._anchor(settings.LOG_FILE)
