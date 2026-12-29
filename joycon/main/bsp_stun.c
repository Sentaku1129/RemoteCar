/**
 * bsp_stun.c - STUN 打洞实现 UDP P2P 直连
 *
 * 架构 (自上而下):
 *   [对外接口]  stun_set_role / stun_post_cmd / stun_p2p_send_json ...
 *               调用方只接触这几个函数, 全部非阻塞
 *   [管理任务 stun_mgr_task]  命令队列串行分发 + 周期维护
 *               所有阻塞操作 (DNS/STUN 查询) 收敛在此, 不阻塞调用方
 *               维护: 周期刷新 NAT 映射 / initiator 断链重发 700
 *   [收发任务 stun_rx_task / stun_tx_task]  P2P 报文层
 *               rx: select 阻塞收包, 回 ACK, 业务回调 parser
 *               tx: 探测(打洞) / 保活 / 业务队列串行 sendto
 *   [STUN 协议层]  stun_query_on_socket / get_mapping / recheck
 *               RFC 5389 Binding 交换, 查询与 P2P 共用同一 socket
 *
 * 建链流程 (code 700 双向交换):
 *   1. 双方各自 STUN 查询拿到公网 ip:port (同 socket 后续复用)
 *   2. 遥控器(initiator)开机发 700, 车(responder)回发 700, 交换地址
 *   3. 双方周期互发探测包打洞, 首包互通即 CONNECTED, 业务 JSON 走 P2P
 *
 * 断链自愈:
 *   心跳(STUN_P2P_KEEPALIVE_MS)内无对端报文 → 回落 MQTT 兑底;
 *   车(responder) 打洞超时 → 静默待命, 只维护映射等遥控器重连;
 *   遥控器(initiator) 未连接时每 STUN_MGR_CYCLE_MS 重发 700 重试交换
 *
 * 限制: 对称型 NAT (Symmetric NAT) 无法打洞, 双方至少一端为锥形 NAT
 */
#include <string.h>
#include <stdlib.h>
#include "esp_log.h"
#include "esp_mac.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "bsp_stun.h"

static const char *TAG = "STUN";

/* ==================== 全局状态 ==================== */

stun_p2p_state_t g_stun_p2p_state = STUN_P2P_IDLE;
stun_map_t g_stun_map = {0};

/* ==================== STUN 协议层: 查询与映射维护 ==================== */

/* RFC 5389 报文常量 */
#define STUN_MAGIC_COOKIE      0x2112A442
#define STUN_HDR_LEN           20
#define STUN_ATTR_MAPPED_ADDR  0x0001
#define STUN_ATTR_XOR_ADDR     0x0020
#define STUN_TX_ID_LEN         12

static int s_udp_sock = -1;                 /* STUN 查询 + P2P 共用 socket (对外端口一致) */
static struct sockaddr_in s_peer_addr;      /* 对端公网地址 */
static bool s_peer_valid = false;
static bool s_p2p_running = false;
static bool s_p2p_stopped = false;          /* 软停机 */
static uint32_t s_punch_seq = 0;
static volatile TickType_t s_last_rx_tick = 0; /* 最后一次收到对端任意报文的时间 */
static volatile bool s_stun_busy = false;      /* mgr 正在本 socket 上查 STUN, rx 让出收包权 */
static volatile TickType_t s_last_recheck_post = 0; /* 上次投递复查命令时间 (限流) */
static void (*s_parser)(const char *) = NULL;
static QueueHandle_t s_tx_queue = NULL;
static TaskHandle_t s_tx_task_handle = NULL;
static TaskHandle_t s_rx_task_handle = NULL;

/* 异步管理任务: 命令队列 + 串行处理 (STUN 查询/打洞启动均在此任务, 不阻塞调用方) */
typedef struct
{
    stun_cmd_t cmd;
    uint32_t peer_ip;    /* 网络字节序 */
    uint16_t peer_port;   /* 网络字节序 */
    void (*callback)(void);
    void (*parser)(const char *);
} stun_cmd_msg_t;
static QueueHandle_t s_cmd_queue = NULL;
static TaskHandle_t s_mgr_task_handle = NULL;

/* 重交换时使用的上报回调 (首次 EXCHANGE/QUERY 时记录, RECHECK 复用) */
static void (*s_report_cb)(void) = NULL;

/* 角色标记: initiator(遥控器)断开时周期重发 700 重试交换;
 * responder(车)断开时静默待命, 只维护映射等遥控器重连 */
static bool s_initiator = false;
/* 模块启动过至少一条命令 (mgr 维护周期的开启条件) */
static bool s_ever_started = false;

/* 本机 MAC (心跳携带) 与绑定对端 MAC (身份校验) */
static uint8_t s_local_mac[STUN_P2P_MAC_LEN] = {0};
static uint8_t s_peer_mac[STUN_P2P_MAC_LEN] = {0};
static bool s_peer_mac_valid = false;

typedef struct
{
    char *data;
    bool dynamic;
} stun_msg_t;

/* MAC 字符串 "AABBCCDDEEFF" -> 6 字节; 非法格式返回 false */
static bool mac_str_to_bytes(const char *str, uint8_t *out)
{
    if (str == NULL || strlen(str) != 12)
    {
        return false;
    }
    for (int i = 0; i < STUN_P2P_MAC_LEN; i++)
    {
        char byte[3] = {str[i * 2], str[i * 2 + 1], 0};
        char *end = NULL;
        long v = strtol(byte, &end, 16);
        if (end == byte || *end != '\0' || v < 0 || v > 255)
        {
            return false;
        }
        out[i] = (uint8_t)v;
    }
    return true;
}

/* ---------------- 工具 ---------------- */
static void p2p_build_hdr(uint8_t *buf, uint8_t type, uint32_t seq)
{
    /* [0..3] magic | [4] type (0=探测 1=探测ACK 2=业务JSON) | [5..7] rsv | [8..11] seq */
    uint32_t magic = htonl(STUN_P2P_MAGIC);
    memcpy(buf, &magic, 4);
    buf[4] = type;
    buf[5] = 0;
    buf[6] = 0;
    buf[7] = 0;
    uint32_t seq_n = htonl(seq);
    memcpy(buf + 8, &seq_n, 4);
}

static bool p2p_parse_hdr(const uint8_t *buf, int len, uint8_t *type, uint32_t *seq)
{
    if (len < STUN_P2P_HDR_LEN)
    {
        return false;
    }
    uint32_t magic = 0;
    memcpy(&magic, buf, 4);
    if (ntohl(magic) != STUN_P2P_MAGIC)
    {
        return false;
    }
    *type = buf[4];
    uint32_t s = 0;
    memcpy(&s, buf + 8, 4);
    *seq = ntohl(s);
    return true;
}

static bool sock_wait_readable(int sock, int timeout_ms)
{
    fd_set rfds;
    struct timeval tv = {
        .tv_sec = timeout_ms / 1000,
        .tv_usec = (timeout_ms % 1000) * 1000,
    };
    FD_ZERO(&rfds);
    FD_SET(sock, &rfds);
    return select(sock + 1, &rfds, NULL, NULL, &tv) > 0;
}

/* 投递复查命令到 mgr (rx/tx 任务调用), 带 2s 限流:
 * 同类触发源 (地址变化/链路静默) 可能连续发生, 无限流会
 * 挤满深度仅 4 的命令队列, 挤掉其他命令 */
static void post_recheck_cmd(void)
{
    if (s_cmd_queue == NULL)
    {
        return;
    }
    TickType_t now = xTaskGetTickCount();
    if (s_last_recheck_post != 0 && now - s_last_recheck_post < pdMS_TO_TICKS(2000))
    {
        return; /* 限流窗口内, 已有复查在途 */
    }
    s_last_recheck_post = now;
    stun_cmd_msg_t recheck = {
        .cmd = STUN_CMD_RECHECK_REEXCHANGE,
        .peer_ip = s_peer_addr.sin_addr.s_addr,
        .peer_port = s_peer_addr.sin_port,
    };
    if (xQueueSend(s_cmd_queue, &recheck, 0) != pdTRUE)
    {
        s_last_recheck_post = 0; /* 满了, 下次重试 */
    }
}

/* ---------------- STUN 查询 ---------------- */
/* 在指定 socket 上执行一次 Binding 交换, 结果写入 out_map
 * 与 socket 生命周期解耦: stun_get_mapping 新建 socket 后调用,
 * stun_recheck_mapping 复用 P2P socket 调用 (NAT 重映射检测的关键)
 * 仅限 stun_mgr 任务调用; 查询期间置 s_stun_busy, rx_task 让出收包权,
 * 避免 STUN 响应被 rx_task 抢走导致查询失败 (查询失败会重建 socket,
 * 而 close 一个正被 select 的 socket 属未定义行为) */
static esp_err_t stun_query_on_socket(int sock, stun_map_t *out_map)
{
    /* DNS 解析 STUN 服务器 */
    struct hostent *he = gethostbyname(STUN_SERVER_HOST);
    if (he == NULL || he->h_addr_list[0] == NULL)
    {
        ESP_LOGE(TAG, "dns resolve %s fail", STUN_SERVER_HOST);
        return ESP_FAIL;
    }
    struct sockaddr_in stun_srv = {0};
    stun_srv.sin_family = AF_INET;
    stun_srv.sin_port = htons(STUN_SERVER_PORT);
    memcpy(&stun_srv.sin_addr, he->h_addr_list[0], sizeof(struct in_addr));

    /* Binding Request (RFC 5389) */
    uint8_t req[STUN_HDR_LEN] = {0};
    uint16_t type_len = htons(0x0001);
    memcpy(req, &type_len, 2);
    uint16_t total_len = htons(0);
    memcpy(req + 2, &total_len, 2);
    uint32_t cookie = htonl(STUN_MAGIC_COOKIE);
    memcpy(req + 4, &cookie, 4);
    esp_fill_random(req + 8, STUN_TX_ID_LEN);

    /* 标记查询进行中: rx_task 见此标志跳过 recv, STUN 响应留给自己
     * (volatile 保证 rx_task 所在核立即可见) */
    s_stun_busy = true;
    for (int retry = 0; retry < 3 && !out_map->valid; retry++)
    {
        if (sendto(sock, req, sizeof(req), 0, (struct sockaddr *)&stun_srv, sizeof(stun_srv)) < 0)
        {
            ESP_LOGE(TAG, "stun request send fail");
            continue;
        }

        if (!sock_wait_readable(sock, 1500))
        {
            ESP_LOGW(TAG, "stun response timeout, retry %d", retry + 1);
            continue;
        }

        uint8_t resp[256] = {0};
        int len = recv(sock, resp, sizeof(resp), 0);
        if (len < STUN_HDR_LEN)
        {
            continue;
        }

        /* 校验 magic cookie 与 transaction id */
        uint32_t rcookie = 0;
        memcpy(&rcookie, resp + 4, 4);
        if (ntohl(rcookie) != STUN_MAGIC_COOKIE || memcmp(req + 8, resp + 8, STUN_TX_ID_LEN) != 0)
        {
            continue;
        }

        /* 遍历属性: XOR-MAPPED-ADDRESS 优先, MAPPED-ADDRESS 兑底 */
        int attr_off = STUN_HDR_LEN;
        while (attr_off + 4 <= len)
        {
            uint16_t attr_type = 0, attr_len = 0;
            memcpy(&attr_type, resp + attr_off, 2);
            memcpy(&attr_len, resp + attr_off + 2, 2);
            attr_type = ntohs(attr_type);
            attr_len = ntohs(attr_len);

            if (attr_type == STUN_ATTR_XOR_ADDR && attr_len >= 8)
            {
                uint16_t xport = 0;
                uint32_t xip = 0;
                memcpy(&xport, resp + attr_off + 6, 2);
                memcpy(&xip, resp + attr_off + 8, 4);
                out_map->port = xport ^ htons(STUN_MAGIC_COOKIE >> 16);
                out_map->ip = xip ^ htonl(STUN_MAGIC_COOKIE);
                out_map->valid = true;
            }
            else if (attr_type == STUN_ATTR_MAPPED_ADDR && attr_len >= 8 && !out_map->valid)
            {
                memcpy(&out_map->port, resp + attr_off + 6, 2);
                memcpy(&out_map->ip, resp + attr_off + 8, 4);
                out_map->valid = true;
            }

            attr_off += 4 + ((attr_len + 3) & ~3); /* 属性 4 字节对齐 */
        }

        if (out_map->valid)
        {
            struct in_addr a = {0};
            a.s_addr = out_map->ip;
            ESP_LOGI(TAG, "stun mapping: %s:%u", inet_ntoa(a), ntohs(out_map->port));
        }
    }

    if (!out_map->valid)
    {
        s_stun_busy = false;
        ESP_LOGE(TAG, "stun query fail after retries");
        return ESP_FAIL;
    }
    s_stun_busy = false;
    return ESP_OK;
}

esp_err_t stun_get_mapping(void)
{
    if (s_udp_sock >= 0)
    {
        close(s_udp_sock);
        s_udp_sock = -1;
    }

    /* 绑定随机端口 (系统分配), 该端口即对外映射端口, 后续 P2P 复用 */
    s_udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_udp_sock < 0)
    {
        ESP_LOGE(TAG, "udp socket create fail");
        return ESP_FAIL;
    }
    struct sockaddr_in local = {0};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = INADDR_ANY;
    local.sin_port = htons(0);
    if (bind(s_udp_sock, (struct sockaddr *)&local, sizeof(local)) < 0)
    {
        ESP_LOGE(TAG, "udp bind fail");
        close(s_udp_sock);
        s_udp_sock = -1;
        return ESP_FAIL;
    }

    g_stun_map.valid = false;
    return stun_query_on_socket(s_udp_sock, &g_stun_map);
}

/* 复用 P2P 同一 socket 复查映射是否变化 (NAT 重映射检测)
 * 返回 1 = 映射发生变化 (g_stun_map 已更新);
 *         0 = 未变化; -1 = 查询失败 (网络异常) */
static int stun_recheck_mapping(void)
{
    if (s_udp_sock < 0)
    {
        /* socket 不存在(未初始化), 退化为完整查询 */
        return (stun_get_mapping() == ESP_OK) ? 1 : -1;
    }

    stun_map_t new_map = {0};
    if (stun_query_on_socket(s_udp_sock, &new_map) != ESP_OK)
    {
        ESP_LOGW(TAG, "recheck query fail");
        return -1;
    }

    if (new_map.ip != g_stun_map.ip || new_map.port != g_stun_map.port)
    {
        struct in_addr a = {0};
        a.s_addr = new_map.ip;
        ESP_LOGW(TAG, "nat mapping CHANGED -> %s:%u, need re-exchange", inet_ntoa(a), ntohs(new_map.port));
        g_stun_map = new_map;
        return 1;
    }
    return 0;
}

/* ==================== 内部任务层 ==================== */

/* ---------------- P2P 接收任务: 阻塞收包 + 回 ACK + 业务解析 ----------------
 * 任何来自对端的合法报文(探测/ACK/业务)都会刷新 s_last_rx_tick,
 * 发送任务据此判断链路活性: 连接态下一个心跳周期内无任何收包则判定
 * 链路失效, 数据自动切回 MQTT (发送分流只认 STUN_P2P_CONNECTED)
 *
 * 身份校验 (探测/复查请求携带 6B 发送方 MAC):
 *   MAC 不匹配绑定对端 → 丢弃;
 *   MAC 匹配但来源 ip:port 与登记不符 → 对端 NAT 重映射,
 *     更新 peer 地址继续用新地址通信, 并回 REQ_RECHECK(3)
 *     要求对方通过 STUN 服务器确认自身映射 */
static void stun_p2p_rx_task(void *arg)
{
    uint8_t rxbuf[512] = {0};

    while (s_p2p_running)
    {
        if (!sock_wait_readable(s_udp_sock, 100))
        {
            continue;
        }

        /* mgr 任务正在本 socket 上查 STUN: 让出收包权,
         * STUN 响应留给查询方收取, 抢走会导致其查询失败 */
        if (s_stun_busy)
        {
            continue;
        }

        struct sockaddr_in from = {0};
        socklen_t from_len = sizeof(from);
        int len = recvfrom(s_udp_sock, rxbuf, sizeof(rxbuf) - 1, 0, (struct sockaddr *)&from, &from_len);

        /* 复查后 recv 可能恰好捕获 STUN 响应 (busy 标志置位前的窗口),
         * 非 P2P 报文直接丢弃, 不影响链路状态判定 */
        uint8_t type = 0;
        uint32_t seq = 0;
        if (len < STUN_P2P_HDR_LEN || !p2p_parse_hdr(rxbuf, len, &type, &seq))
        {
            continue;
        }

        /* ---- MAC 身份校验 (仅携带 MAC 的报文: 探测/复查请求) ---- */
        if (type == STUN_P2P_TYPE_PROBE || type == STUN_P2P_TYPE_REQ_RECHECK)
        {
            if (len < STUN_P2P_HDR_LEN + STUN_P2P_MAC_LEN)
            {
                continue; /* 长度不够, 非法包 */
            }
            if (s_peer_mac_valid &&
                memcmp(rxbuf + STUN_P2P_HDR_LEN, s_peer_mac, STUN_P2P_MAC_LEN) != 0)
            {
                ESP_LOGW(TAG, "peer mac mismatch, drop");
                continue; /* MAC 不是绑定设备, 丢弃 */
            }
        }

        /* ---- 来源地址校验与 NAT 重映射自适应 ---- */
        if (s_peer_valid)
        {
            bool addr_changed = (from.sin_addr.s_addr != s_peer_addr.sin_addr.s_addr ||
                                 from.sin_port != s_peer_addr.sin_port);
            if (addr_changed)
            {
                if (type == STUN_P2P_TYPE_ACK)
                {
                    continue; /* ACK 无 MAC 可验, 地址变了不可信, 丢弃 */
                }

                /* MAC 已验通过但地址变了 → 对端 NAT 重映射:
                 * 信任并更新 peer 地址 (MAC 身份优先于地址),
                 * 同时回 REQ_RECHECK 要求对方 STUN 自查确认 */
                ESP_LOGW(TAG, "peer addr changed, update & request recheck");
                s_peer_addr = from;
                if (g_stun_p2p_state == STUN_P2P_CONNECTED)
                {
                    g_stun_p2p_state = STUN_P2P_PUNCHING; /* 重验证 */
                }

                uint8_t req[STUN_P2P_HDR_LEN + STUN_P2P_MAC_LEN] = {0};
                p2p_build_hdr(req, STUN_P2P_TYPE_REQ_RECHECK, ++s_punch_seq);
                memcpy(req + STUN_P2P_HDR_LEN, s_local_mac, STUN_P2P_MAC_LEN);
                sendto(s_udp_sock, req, sizeof(req), 0, (struct sockaddr *)&from, sizeof(from));
            }
        }

        s_last_rx_tick = xTaskGetTickCount();

        if (type == STUN_P2P_TYPE_PROBE)
        {
            /* 探测/心跳包: 立即应答; 首次收到对端包即代表双向可通 */
            uint8_t ack[STUN_P2P_HDR_LEN] = {0};
            p2p_build_hdr(ack, STUN_P2P_TYPE_ACK, seq);
            sendto(s_udp_sock, ack, sizeof(ack), 0, (struct sockaddr *)&from, sizeof(from));

            if (!s_p2p_stopped && g_stun_p2p_state != STUN_P2P_CONNECTED)
            {
                g_stun_p2p_state = STUN_P2P_CONNECTED;
                ESP_LOGI(TAG, "p2p CONNECTED (punch ok)");
            }
        }
        else if (type == STUN_P2P_TYPE_ACK)
        {
            /* ACK: 探测应答, 打洞成功的另一路径 */
            if (!s_p2p_stopped && g_stun_p2p_state != STUN_P2P_CONNECTED)
            {
                g_stun_p2p_state = STUN_P2P_CONNECTED;
                ESP_LOGI(TAG, "p2p CONNECTED (ack recv)");
            }
        }
        else if (type == STUN_P2P_TYPE_REQ_RECHECK)
        {
            /* 对端要求自查映射: 投递 mgr 复查 (复用同 socket,
             * 变化则重发 700 重新交换), 限流防重复投递 */
            ESP_LOGW(TAG, "peer requests mapping recheck");
            post_recheck_cmd();
        }
        else if (type == STUN_P2P_TYPE_JSON && s_parser != NULL && !s_p2p_stopped)
        {
            /* 业务 JSON */
            rxbuf[len] = 0;
            s_parser((char *)(rxbuf + STUN_P2P_HDR_LEN));
        }
    }

    vTaskDelete(NULL);
}

/* ---------------- P2P 发送任务: 探测/保活 + 业务队列 ----------------
 * 打洞期: STUN_P2P_PUNCH_INTERVAL_MS 探测包;
 *         超过 STUN_P2P_PUNCH_TIMEOUT_MS 仍未通 → 静默待命
 *         (responder 停探测等遥控器重连; initiator 由 mgr 周期重发 700)
 * 连接期: 每个保活周期(STUN_P2P_KEEPALIVE_MS)发心跳探测 +
 *         检查同期是否收到对端任意报文, 未收到则判定链路失效
 *         回落打洞态 (数据自动切 MQTT 兑底) */
static void stun_p2p_tx_task(void *arg)
{
    TickType_t last_punch = 0;
    TickType_t punch_start = 0;

    while (s_p2p_running)
    {
        TickType_t now = xTaskGetTickCount();
        bool connected = (g_stun_p2p_state == STUN_P2P_CONNECTED);
        bool waiting = (g_stun_p2p_state == STUN_P2P_IDLE); /* 静默待命 */
        uint32_t interval = connected ? STUN_P2P_KEEPALIVE_MS : STUN_P2P_PUNCH_INTERVAL_MS;

        /* 进入打洞态时记录起点 */
        if (!connected && !waiting && punch_start == 0)
        {
            punch_start = now;
        }
        if (connected)
        {
            punch_start = 0;
        }

        if (!s_p2p_stopped && !waiting && s_peer_valid && now - last_punch >= pdMS_TO_TICKS(interval))
        {
            last_punch = now;

            /* 打洞超时: 持续不通超过阔值 → 静默待命
             * (responder 等遥控器重连; initiator 由 mgr 周期重发 700)
             * rx_task 仍在监听, 随时可被 700/update_peer 唤醒 */
            if (!connected && punch_start != 0 &&
                now - punch_start > pdMS_TO_TICKS(STUN_P2P_PUNCH_TIMEOUT_MS))
            {
                ESP_LOGW(TAG, "punch timeout %dms, stand by and keep mapping", STUN_P2P_PUNCH_TIMEOUT_MS);
                g_stun_p2p_state = STUN_P2P_IDLE;
                punch_start = 0;
                continue;
            }

            /* 连接态链路检测: 距最近一次收包超过保活周期:
             * 1. 状态降 PUNCHING → 数据自动切回 MQTT 兑底
             * 2. 投递 mgr 任务复查自身 NAT 映射 (阻塞查询不往 tx_task 里塞)
             * 3. 复查发现映射变化时 mgr 会重发 700 重新交换 (见 RECHECK 命令)
             * 刷新 last_rx_tick 避免每个保活周期重复投递复查命令 */
            if (connected && (int32_t)(now - s_last_rx_tick) > pdMS_TO_TICKS(STUN_P2P_KEEPALIVE_MS))
            {
                ESP_LOGW(TAG, "p2p silent over %dms, recheck mapping & fallback to mqtt", STUN_P2P_KEEPALIVE_MS);
                g_stun_p2p_state = STUN_P2P_PUNCHING;
                s_last_rx_tick = now; /* 防重复投递窗口 */

                post_recheck_cmd();
            }

            /* 心跳/探测包: 头 + 本机 MAC (对方校验身份,
             * MAC 匹配但地址变了会触发对方回 REQ_RECHECK) */
            uint8_t probe[STUN_P2P_HDR_LEN + STUN_P2P_MAC_LEN] = {0};
            p2p_build_hdr(probe, STUN_P2P_TYPE_PROBE, ++s_punch_seq);
            memcpy(probe + STUN_P2P_HDR_LEN, s_local_mac, STUN_P2P_MAC_LEN);
            sendto(s_udp_sock, probe, sizeof(probe), 0, (struct sockaddr *)&s_peer_addr, sizeof(s_peer_addr));
        }

        /* 业务消息: 仅连接态发送, 未连接直接丢弃 (发件方已回落 MQTT) */
        stun_msg_t msg;
        if (s_tx_queue != NULL && xQueueReceive(s_tx_queue, &msg, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            if (msg.data != NULL)
            {
                if (!s_p2p_stopped && g_stun_p2p_state == STUN_P2P_CONNECTED)
                {
                    /* 头 + JSON 一次 sendto (UDP 原子性) */
                    int json_len = strlen(msg.data);
                    int total = STUN_P2P_HDR_LEN + json_len;
                    uint8_t *pkt = malloc(total);
                    if (pkt != NULL)
                    {
                        p2p_build_hdr(pkt, STUN_P2P_TYPE_JSON, ++s_punch_seq);
                        memcpy(pkt + STUN_P2P_HDR_LEN, msg.data, json_len);
                        sendto(s_udp_sock, pkt, total, 0, (struct sockaddr *)&s_peer_addr, sizeof(s_peer_addr));
                        free(pkt);
                    }
                }
                else
                {
                    ESP_LOGD(TAG, "p2p not connected, drop msg");
                }
                if (msg.dynamic)
                {
                    free(msg.data);
                }
            }
        }
    }

    vTaskDelete(NULL);
}

/* ---------------- 管理任务: 命令分发 + 周期维护 ----------------
 * (内部任务, 归属于任务层; 阻塞查询均在此, 不阻塞调用方)
 * 维护内容 (每 STUN_MGR_CYCLE_MS 轮转, 无命令时也运行):
 *   1. 周期刷新自身映射 (每 STUN_MAP_REFRESH_CYCLES 轮一次, 保 NAT 映射新鲜)
 *   2. initiator(遥控器) 未连接时: 重发 700 重试交换 (对方可能重启/换地址)
 *   3. responder(车): 无主动重试, 静默待命等遥控器发来 700 */
static void stun_mgr_task(void *arg)
{
    stun_cmd_msg_t cmd_msg;
    uint32_t cycle_cnt = 0;
    TickType_t last_cycle = xTaskGetTickCount();

    while (1)
    {
        /* 队列阻塞带超时: 有命令立即处理, 无命令则到点做维护 */
        if (xQueueReceive(s_cmd_queue, &cmd_msg, pdMS_TO_TICKS(STUN_MGR_CYCLE_MS)) != pdTRUE)
        {
            cmd_msg.cmd = STUN_CMD_INVALID; /* 超时 → 维护周期 */
        }

        /* ---------- 命令分发 ---------- */
        switch (cmd_msg.cmd)
        {
        case STUN_CMD_QUERY_REPORT:
            if (stun_get_mapping() == ESP_OK && cmd_msg.callback != NULL)
            {
                cmd_msg.callback(); /* 上报 700 等 */
            }
            /* 云端链路建立即开启周期维护 (保 NAT TTL);
             * 清除软停机标志: 重新绑定后恢复收发 */
            s_ever_started = true;
            s_p2p_stopped = false;
            break;

        case STUN_CMD_EXCHANGE_PUNCH:
            /* 查询(若未查过) → 回调回发 700 → 打洞 */
            if (!g_stun_map.valid)
            {
                stun_get_mapping();
            }
            if (g_stun_map.valid)
            {
                if (cmd_msg.callback != NULL)
                {
                    cmd_msg.callback();
                }
                s_ever_started = true;
                stun_p2p_start(cmd_msg.peer_ip, cmd_msg.peer_port, cmd_msg.parser);
            }
            else
            {
                ESP_LOGE(TAG, "exchange punch: mapping fail");
            }
            break;

        case STUN_CMD_PUNCH:
            /* 映射未就绪则先查询 */
            if (!g_stun_map.valid)
            {
                stun_get_mapping();
            }
            /* peer 地址为 0: 仅获取/维持映射 (车端开机预持/重新绑定), 不启动打洞;
             * 也要置 s_ever_started 开启周期维护: 待命期间持续刷新映射
             * 保 NAT TTL, 否则遥控器重连时交换到的是过期地址。
             * 清除软停机标志: 重新绑定后需恢复收发 (原停机是解绑触发的) */
            if (g_stun_map.valid)
            {
                s_ever_started = true;
                s_p2p_stopped = false;
                if (cmd_msg.peer_ip != 0 && cmd_msg.peer_port != 0)
                {
                    stun_p2p_start(cmd_msg.peer_ip, cmd_msg.peer_port, cmd_msg.parser);
                }
            }
            break;

        case STUN_CMD_RECHECK_REEXCHANGE:
            /* 心跳静默触发: 复查自身映射(复用同一 socket),
             * 变化 → 重发 700 通知对端新地址 (对端收到会 update_peer 重打洞);
             * 未变 → 静默是对端问题(离线/NAT超时), 保持 PUNCHING 继续试 */
            if (stun_recheck_mapping() > 0 && s_report_cb != NULL)
            {
                ESP_LOGW(TAG, "mapping changed, re-exchange via 700");
                s_report_cb();
            }
            break;

        default:
            break;
        }

        /* ---------- 周期维护 (需已启动过 P2P) ---------- */
        if (!s_ever_started || s_p2p_stopped)
        {
            continue;
        }

        TickType_t now = xTaskGetTickCount();
        if (now - last_cycle < pdMS_TO_TICKS(STUN_MGR_CYCLE_MS))
        {
            continue;
        }
        last_cycle = now;
        cycle_cnt++;

        /* 1. 周期刷新映射: 复用 socket 刷新保 NAT TTL;
         *    变化则立即重发 700 (NAT 重映射自愈) */
        if (g_stun_map.valid && (cycle_cnt % STUN_MAP_REFRESH_CYCLES == 0))
        {
            int rc = stun_recheck_mapping();
            if (rc > 0 && s_report_cb != NULL)
            {
                ESP_LOGW(TAG, "periodic refresh: mapping changed, re-exchange via 700");
                s_report_cb();
            }
            else if (rc < 0)
            {
                /* 查询失败: socket 可能已失效, 重建 */
                ESP_LOGW(TAG, "periodic refresh fail, re-get mapping");
                stun_get_mapping();
                if (s_initiator && s_report_cb != NULL)
                {
                    /* 新 socket 新映射, 必须重新交换 */
                    s_report_cb();
                }
            }
        }

        /* 2. initiator(遥控器) 断链重试: 未连接时每 STUN_MGR_CYCLE_MS 重发 700
         *    触发交换 (对端重启/开机 700 发布失败场景自愈);
         *    IDLE(打洞超时静默待命) 也要重试: 只有主动重发 700 才能唤醒对端 */
        if (s_initiator && g_stun_p2p_state != STUN_P2P_CONNECTED &&
            g_stun_map.valid && s_report_cb != NULL)
        {
            ESP_LOGI(TAG, "initiator retry exchange via 700");
            s_report_cb();
        }
    }
}

/* ==================== 对外接口 ==================== */

void stun_set_role(bool initiator)
{
    s_initiator = initiator;

    /* 顺便读一次本机 MAC (心跳携带); esp_read_mac 重复调用无害 */
    esp_read_mac(s_local_mac, ESP_MAC_WIFI_STA);

    ESP_LOGI(TAG, "role: %s", initiator ? "initiator(controller)" : "responder(car)");
}

void stun_set_peer_mac(const char *mac_str)
{
    if (!mac_str_to_bytes(mac_str, s_peer_mac))
    {
        ESP_LOGW(TAG, "peer mac invalid: %s (skip verify)", mac_str ? mac_str : "NULL");
        s_peer_mac_valid = false;
        return;
    }
    s_peer_mac_valid = true;
    ESP_LOGI(TAG, "peer mac registered: %s", mac_str);
}

esp_err_t stun_post_cmd(stun_cmd_t cmd, uint32_t peer_ip, uint16_t peer_port, void (*callback)(void), void (*parser)(const char *))
{
    /* 惰性创建管理任务 */
    if (s_mgr_task_handle == NULL)
    {
        s_cmd_queue = xQueueCreate(4, sizeof(stun_cmd_msg_t));
        if (s_cmd_queue == NULL)
        {
            return ESP_ERR_NO_MEM;
        }
        if (xTaskCreatePinnedToCore(stun_mgr_task, "stun_mgr", 1024 * 4, NULL, 5, &s_mgr_task_handle, 0) != pdPASS)
        {
            vQueueDelete(s_cmd_queue);
            s_cmd_queue = NULL;
            return ESP_FAIL;
        }
    }

    /* 记录上报回调供 RECHECK 重交换复用 (仅带 callback 的命令更新) */
    if (callback != NULL)
    {
        s_report_cb = callback;
    }

    stun_cmd_msg_t msg = {
        .cmd = cmd,
        .peer_ip = peer_ip,
        .peer_port = peer_port,
        .callback = callback,
        .parser = parser,
    };

    if (xQueueSend(s_cmd_queue, &msg, 0) != pdTRUE)
    {
        ESP_LOGW(TAG, "cmd queue full");
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t stun_p2p_start(uint32_t peer_ip, uint16_t peer_port, void (*parser)(const char *))
{
    if (s_udp_sock < 0 || !g_stun_map.valid)
    {
        ESP_LOGE(TAG, "stun mapping not ready, call stun_get_mapping() first");
        return ESP_ERR_INVALID_STATE;
    }

    s_peer_addr.sin_family = AF_INET;
    s_peer_addr.sin_addr.s_addr = peer_ip;
    s_peer_addr.sin_port = peer_port;
    s_peer_valid = true;
    s_parser = parser;
    s_p2p_stopped = false;
    s_punch_seq = 0;
    s_last_rx_tick = xTaskGetTickCount();
    g_stun_p2p_state = STUN_P2P_PUNCHING;
    s_ever_started = true; /* 启动 mgr 维护周期 */

    if (!s_p2p_running)
    {
        s_p2p_running = true;
        if (s_tx_queue == NULL)
        {
            s_tx_queue = xQueueCreate(8, sizeof(stun_msg_t));
        }
        /* 收发分离为两个独立任务: rx 阻塞收包不阻塞 tx 的保活节奏,
         * tx 队列发送也不阻塞 rx 的 ACK 及时应答 */
        xTaskCreatePinnedToCore(stun_p2p_rx_task, "stun_rx", 1024 * 4, NULL, 5, &s_rx_task_handle, 0);
        xTaskCreatePinnedToCore(stun_p2p_tx_task, "stun_tx", 1024 * 4, NULL, 5, &s_tx_task_handle, 0);
    }

    struct in_addr a = {0};
    a.s_addr = peer_ip;
    ESP_LOGI(TAG, "p2p punching to %s:%u", inet_ntoa(a), ntohs(peer_port));
    return ESP_OK;
}

esp_err_t stun_p2p_update_peer(uint32_t peer_ip, uint16_t peer_port)
{
    if (!s_p2p_running)
    {
        return ESP_ERR_INVALID_STATE;
    }

    /* 地址未变化: 重复的 700 交换报文, 忽略 */
    if (s_peer_addr.sin_addr.s_addr == peer_ip && s_peer_addr.sin_port == peer_port)
    {
        return ESP_OK;
    }

    s_peer_addr.sin_family = AF_INET;
    s_peer_addr.sin_addr.s_addr = peer_ip;
    s_peer_addr.sin_port = peer_port;
    s_peer_valid = true;

    /* 重回打洞态: 用新地址重新探测 */
    g_stun_p2p_state = STUN_P2P_PUNCHING;
    s_last_rx_tick = xTaskGetTickCount();

    struct in_addr a = {0};
    a.s_addr = peer_ip;
    ESP_LOGI(TAG, "peer updated -> %s:%u, re-punching", inet_ntoa(a), ntohs(peer_port));
    return ESP_OK;
}

void stun_p2p_stop(void)
{
    s_p2p_stopped = true;
    s_peer_valid = false;
    s_ever_started = false; /* 停机后不再做周期维护 (mgr 维护需显式重启) */
    g_stun_p2p_state = STUN_P2P_IDLE;
    ESP_LOGI(TAG, "p2p stop");
}

esp_err_t stun_p2p_send_json(char *data, bool dynamic)
{
    if (data == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_p2p_running || s_p2p_stopped || g_stun_p2p_state != STUN_P2P_CONNECTED)
    {
        if (dynamic)
        {
            free(data);
        }
        return ESP_ERR_INVALID_STATE;
    }

    stun_msg_t msg = {.data = data, .dynamic = dynamic};
    if (xQueueSend(s_tx_queue, &msg, 0) != pdTRUE)
    {
        ESP_LOGW(TAG, "tx queue full, drop");
        if (dynamic)
        {
            free(data);
        }
        return ESP_FAIL;
    }
    return ESP_OK;
}
