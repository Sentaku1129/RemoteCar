"""Cloudflare D1 HTTP 客户端（REST API）

供 D1Database（app/database_d1.py）使用：POST /d1/database/{id}/query。
单条语句一次请求（D1 无跨请求事务，多语句走 batch 端点保原子）。
凭证：.env 的 CF_ACCOUNT_ID / CF_D1_DATABASE_ID / CF_API_TOKEN。
"""
import json
import ssl
import time
import urllib.request
import urllib.error

from app.logger import get_logger
from app.config import settings

logger = get_logger("d1")

API_BASE = "https://api.cloudflare.com/client/v4/accounts"


class D1Error(Exception):
    pass


# SSL 上下文: 优先 certifi CA 包, 兜底系统证书链。
# 宝塔自编译 Python 常缺系统 CA bundle (CERTIFICATE_VERIFY_FAILED), certifi 显式提供
def _ssl_context() -> ssl.SSLContext:
    try:
        import certifi
        return ssl.create_default_context(cafile=certifi.where())
    except ImportError:
        return ssl.create_default_context()


def _cfg():
    account = settings.CF_ACCOUNT_ID
    db_id = settings.CF_D1_DATABASE_ID
    token = settings.CF_API_TOKEN
    return account, db_id, token


def _request(url: str, payload: dict, token: str, retries: int = 3) -> dict:
    body = json.dumps(payload).encode()
    ctx = _ssl_context()
    last_err = None
    for attempt in range(retries + 1):
        req = urllib.request.Request(
            url, data=body, method="POST",
            headers={"Authorization": f"Bearer {token}",
                     "Content-Type": "application/json",
                     "User-Agent": "smart-car/1.0"})
        try:
            with urllib.request.urlopen(req, timeout=30, context=ctx) as r:
                out = json.loads(r.read())
            if not out.get("success"):
                errs = out.get("errors") or []
                raise D1Error(f"D1 返回失败: {errs}")
            return out
        except urllib.error.HTTPError as e:
            # 读响应体拿 D1 具体错误（400/401/403 等）
            try:
                detail = e.read().decode("utf-8", "replace")[:500]
            except Exception:
                detail = str(e)
            last_err = f"HTTP {e.code}: {detail}"
            if e.code >= 500 and attempt < retries:
                logger.warning("D1 服务端错误(%s)，重试", e.code)
                time.sleep(0.5 * (2 ** attempt))
                continue
            raise D1Error(f"D1 请求失败: {last_err}")
        except (urllib.error.URLError, TimeoutError) as e:
            last_err = e
            if attempt < retries:
                wait = 0.5 * (2 ** attempt)
                logger.warning("D1 请求失败(%s)，%.1fs 后重试", e, wait)
                time.sleep(wait)
    raise D1Error(f"D1 请求失败（已重试 {retries} 次）: {last_err}")


def query(sql: str, params: list = None) -> list[dict]:
    """单语句查询，返回 results 列表（dict 列表，无结果为 []）"""
    account, db_id, token = _cfg()
    if not all([account, db_id, token]):
        raise D1Error("D1 未配置：.env 需要 CF_ACCOUNT_ID / CF_D1_DATABASE_ID / CF_API_TOKEN")
    out = _request(f"{API_BASE}/{account}/d1/database/{db_id}/query",
                   {"sql": sql, "params": params or []}, token)
    return out["result"][0].get("results", [])


def execute(sql: str, params: list = None) -> int:
    """单语句写操作，返回受影响行数（meta.changes）"""
    account, db_id, token = _cfg()
    if not all([account, db_id, token]):
        raise D1Error("D1 未配置：.env 需要 CF_ACCOUNT_ID / CF_D1_DATABASE_ID / CF_API_TOKEN")
    out = _request(f"{API_BASE}/{account}/d1/database/{db_id}/query",
                   {"sql": sql, "params": params or []}, token)
    return int(out["result"][0].get("meta", {}).get("changes", 0))


def batch(statements: list) -> list:
    """多语句原子批量：[(sql, params), ...]，返回每条 results

    实测 /query 端点支持分号串联的多条语句（数组请求体报 7400，被拒）；
    但参数只能整体传一份，故要求各语句参数一致或无参。
    含参多步事务改用条件表达式合成单语句，见 database_d1 各方法。
    """
    account, db_id, token = _cfg()
    if not all([account, db_id, token]):
        raise D1Error("D1 未配置：.env 需要 CF_ACCOUNT_ID / CF_D1_DATABASE_ID / CF_API_TOKEN")

    # 校验：全部语句参数相同（或都为空）才能用分号拼接共享 params
    first_params = statements[0][1] or []
    for _, params in statements:
        if (params or []) != first_params:
            raise D1Error("batch 各语句参数不一致，请改用单语句实现")

    sql = "; ".join(s.strip().rstrip(";") for s, _ in statements)
    out = _request(f"{API_BASE}/{account}/d1/database/{db_id}/query",
                   {"sql": sql, "params": first_params}, token)
    result = out.get("result")
    results = result if isinstance(result, list) else [result]
    return [r.get("results", []) if isinstance(r, dict) else [] for r in results]


def scalar(sql: str, params: list = None):
    """查单个值（第一行第一列），无结果返回 None"""
    rows = query(sql, params)
    if not rows:
        return None
    first = rows[0]
    return next(iter(first.values()), None) if first else None
