"""Cloudflare R2 存储（boto3 S3 兼容实现）

用于 OTA 固件管理：上传 / 列表 / 删除对象，生成公开下载 URL。
配置来自 .env：R2_ACCESS_KEY_ID / R2_SECRET_ACCESS_KEY / R2_BUCKET / R2_PUBLIC_URL
"""
import os
import secrets

import boto3
from botocore.config import Config

from app.logger import get_logger
from app.config import settings

logger = get_logger("r2")

_client = None


class R2Error(Exception):
    pass


def _cfg():
    ak = getattr(settings, "R2_ACCESS_KEY_ID", "") or os.environ.get("R2_ACCESS_KEY_ID", "")
    sk = getattr(settings, "R2_SECRET_ACCESS_KEY", "") or os.environ.get("R2_SECRET_ACCESS_KEY", "")
    bucket = getattr(settings, "R2_BUCKET", "") or os.environ.get("R2_BUCKET", "") or "smartcar"
    public = getattr(settings, "R2_PUBLIC_URL", "") or os.environ.get("R2_PUBLIC_URL", "")
    return ak, sk, bucket, public


def _s3():
    global _client
    if _client is not None:
        return _client
    ak, sk, _, _ = _cfg()
    if not ak or not sk:
        raise R2Error("R2 未配置：请在 .env 添加 R2_ACCESS_KEY_ID / R2_SECRET_ACCESS_KEY")
    account = getattr(settings, "CF_ACCOUNT_ID", "") or os.environ.get("CF_ACCOUNT_ID", "")
    _client = boto3.client(
        "s3",
        endpoint_url=f"https://{account}.r2.cloudflarestorage.com",
        aws_access_key_id=ak,
        aws_secret_access_key=sk,
        region_name="auto",
        config=Config(s3={"addressing_style": "path"}),
    )
    return _client


def object_key(firmware_type: str) -> str:
    """对象键：firmware/{car|joycon}/{随机名}.bin

    用随机名而非「版本_原文件名」，避免公开 URL 中暴露原始文件名与版本信息。
    """
    return f"firmware/{firmware_type}/{secrets.token_hex(8)}.bin"


def public_url(key: str) -> str:
    """对象的公开下载 URL（设备 OTA 用）"""
    _, _, _, public = _cfg()
    if not public:
        raise R2Error("R2_PUBLIC_URL 未配置（R2 控制台开启 r2.dev 公开访问后填入）")
    return f"{public.rstrip('/')}/{key}"


def upload(key: str, content: bytes, content_type: str = "application/octet-stream") -> bool:
    """上传对象，成功返回 True"""
    _, _, bucket, _ = _cfg()
    _s3().put_object(Bucket=bucket, Key=key, Body=content, ContentType=content_type)
    logger.info("R2 上传: %s (%d bytes)", key, len(content))
    return True


def delete(key: str) -> bool:
    """删除对象"""
    _, _, bucket, _ = _cfg()
    _s3().delete_object(Bucket=bucket, Key=key)
    return True


def list_firmware(prefix: str = "firmware/") -> list:
    """列出固件对象，返回 [{key, size, modified}]"""
    _, _, bucket, _ = _cfg()
    resp = _s3().list_objects_v2(Bucket=bucket, Prefix=prefix)
    return [{
        "key": o["Key"],
        "size": o["Size"],
        "modified": str(o.get("LastModified", "")),
    } for o in (resp.get("Contents") or [])]
