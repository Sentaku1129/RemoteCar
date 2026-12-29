"""密码哈希与登录挑战-响应（PBKDF2-SHA256，明文密码不出浏览器）

哈希格式：pbkdf2_sha256$iterations$salt_hex$hash_hex
命令行生成 ADMIN_PASSWORD_HASH：python -m app.auth <密码>
"""
import hashlib
import hmac
import secrets
import threading
import time

from app.logger import get_logger
from app.config import settings

logger = get_logger("auth")

ITERATIONS = 100000
_CHALLENGE_TTL = 120  # 挑战码有效期（秒）
_CHALLENGE_MAX = 200  # 待验证挑战数上限（防内存放大）
_CHALLENGE_RATE = 30       # 每 IP 每 60s 最多发放数（防 CPU DoS：每次发放触发客户端侧 PBKDF2）
_CHALLENGE_RATE_WINDOW = 60

# 待验证的挑战（nonce -> (salt, created_at)）；进程内存存储
_pending_challenges = {}
_challenges_lock = threading.Lock()
# 挑战发放频率（ip -> (count, window_start)）
_challenge_rate = {}


def _gc_challenges(now: float) -> None:
    """清理过期挑战，超上限时淘汰最旧的"""
    with _challenges_lock:
        stale = [k for k, (_, t) in _pending_challenges.items() if now - t > _CHALLENGE_TTL]
        for k in stale:
            _pending_challenges.pop(k, None)
        if len(_pending_challenges) > _CHALLENGE_MAX:
            oldest = sorted(_pending_challenges.items(), key=lambda kv: kv[1][1])
            for k, _ in oldest[:len(_pending_challenges) - _CHALLENGE_MAX]:
                _pending_challenges.pop(k, None)


def _rate_limited(ip: str) -> bool:
    """简单固定窗口限速：超出则 True"""
    now = time.time()
    entry = _challenge_rate.get(ip)
    if not entry or now - entry[1] > _CHALLENGE_RATE_WINDOW:
        _challenge_rate[ip] = (1, now)
        # 顺带清理过期 IP 记录，防长期增长
        expired = [k for k, (c, t) in _challenge_rate.items() if now - t > _CHALLENGE_RATE_WINDOW]
        for k in expired:
            _challenge_rate.pop(k, None)
        return False
    if entry[0] >= _CHALLENGE_RATE:
        return True
    _challenge_rate[ip] = (entry[0] + 1, entry[1])
    return False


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


def issue_challenge(username: str, ip: str = "") -> dict:
    """发放登录挑战；配置哈希时 salt 取自哈希，否则随机生成。

    带 IP 限速与总量上限（挑战本身无认证，防止无成本刷接口）。
    """
    if ip and _rate_limited(ip):
        logger.warning("挑战发放触发限速: %s (IP: %s)", username, ip)
        raise RateLimited("请求过于频繁，请稍后再试")

    now = time.time()
    _gc_challenges(now)

    nonce = secrets.token_hex(16)

    stored_hash = settings.ADMIN_PASSWORD_HASH
    if stored_hash and "$" in stored_hash:
        salt_hex = stored_hash.split("$")[2]
    else:
        salt_hex = secrets.token_hex(16)

    with _challenges_lock:
        _pending_challenges[nonce] = (salt_hex, now)
    return {"nonce": nonce, "salt": salt_hex, "iterations": ITERATIONS}


class RateLimited(Exception):
    """挑战发放频率超限"""
    pass


def verify_challenge(username: str, nonce: str, digest_hex: str) -> bool:
    """校验挑战响应：digest = hex(pbkdf2_sha256(username + ":" + password, salt, iterations))"""
    with _challenges_lock:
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
