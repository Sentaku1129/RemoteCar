"""密码哈希与登录挑战-响应（PBKDF2-SHA256，明文密码不出浏览器）

哈希格式：pbkdf2_sha256$iterations$salt_hex$hash_hex
命令行生成 ADMIN_PASSWORD_HASH：python -m app.auth <密码>
"""
import hashlib
import hmac
import secrets
import time

from app.logger import get_logger
from app.config import settings

logger = get_logger("auth")

ITERATIONS = 100000
_CHALLENGE_TTL = 120  # 挑战码有效期（秒）

# 待验证的挑战（nonce -> (salt, created_at)）；进程内存存储
_pending_challenges = {}


def hash_password(password: str, salt: bytes = None, iterations: int = ITERATIONS) -> str:
    """生成可存储的密码哈希字符串"""
    salt = salt or secrets.token_bytes(16)
    digest = hashlib.pbkdf2_hmac("sha256", password.encode(), salt, iterations)
    return f"pbkdf2_sha256${iterations}${salt.hex()}${digest.hex()}"


def _verify_with_hash(password: str, stored: str) -> bool:
    """按存储格式校验密码"""
    try:
        algo, iterations, salt_hex, hash_hex = stored.split("$")
        if algo != "pbkdf2_sha256":
            return False
        digest = hashlib.pbkdf2_hmac("sha256", password.encode(),
                                     bytes.fromhex(salt_hex), int(iterations))
        return hmac.compare_digest(digest.hex(), hash_hex)
    except (ValueError, AttributeError):
        return False


def issue_challenge(username: str) -> dict:
    """发放登录挑战；配置哈希时 salt 取自哈希，否则随机生成"""
    nonce = secrets.token_hex(16)
    now = time.time()

    for k in [k for k, (_, t) in _pending_challenges.items() if now - t > _CHALLENGE_TTL]:
        _pending_challenges.pop(k, None)

    stored_hash = settings.ADMIN_PASSWORD_HASH
    if stored_hash and "$" in stored_hash:
        salt_hex = stored_hash.split("$")[2]
    else:
        salt_hex = secrets.token_hex(16)

    _pending_challenges[nonce] = (salt_hex, now)
    return {"nonce": nonce, "salt": salt_hex, "iterations": ITERATIONS}


def verify_challenge(username: str, nonce: str, digest_hex: str) -> bool:
    """校验挑战响应：digest = hex(pbkdf2_sha256(username + ":" + password, salt, iterations))"""
    entry = _pending_challenges.pop(nonce, None)
    if entry is None:
        logger.warning("登录挑战无效或已过期: %s", username)
        return False
    salt_hex, created = entry
    if time.time() - created > _CHALLENGE_TTL:
        return False

    salt = bytes.fromhex(salt_hex)
    stored_hash = settings.ADMIN_PASSWORD_HASH

    if stored_hash and "$" in stored_hash:
        return hmac.compare_digest(digest_hex.lower(), stored_hash.split("$")[3].lower())

    # 兼容明文配置：按同样参数重算
    if not settings.ADMIN_PASSWORD:
        return False
    expected = hashlib.pbkdf2_hmac("sha256",
                                   f"{username}:{settings.ADMIN_PASSWORD}".encode(),
                                   salt, ITERATIONS).hex()
    return hmac.compare_digest(digest_hex.lower(), expected.lower())


def verify_plain_login(username: str, password: str) -> bool:
    """表单直传密码的兜底校验"""
    if not secrets.compare_digest(username, settings.ADMIN_USER):
        return False
    stored_hash = settings.ADMIN_PASSWORD_HASH
    if stored_hash and "$" in stored_hash:
        return _verify_with_hash(password, stored_hash)
    if settings.ADMIN_PASSWORD:
        return secrets.compare_digest(password, settings.ADMIN_PASSWORD)
    return False


if __name__ == "__main__":
    import sys
    if len(sys.argv) != 2:
        print("用法: python -m app.auth <密码>")
    else:
        print(hash_password(sys.argv[1]))
