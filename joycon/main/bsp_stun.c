/**
 * bsp_stun.c - STUN 打洞实现 UDP P2P 直连
 *
 * 流程 (遥控器=主动方, 车=被动方):
 *   1. 双方各自 stun_get_mapping() 拿到自己的公网 ip:port
 *   2. 通过 MQTT (code 700/701) 交换公网地址
 *   3. 双方从"同一个本地端口"周期向对方公网地址发探测包 (打洞)
 *   4. NAT A/B 各自建立映射, 探测包互通后进入 CONNECTED
 *   5. 业务 JSON 直接走 UDP P2P, 与 MQTT/ESP-NOW 同格式
 *
 * 限制: 对称型 NAT (Symmetric NAT) 无法打洞, 双方至少一端为锥形 NAT
 */
#include <string.h>
#include <stdlib.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "lwip/dns.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "bsp_stun.h"

static const char *TAG = "STUN";

stun_p2p_state_t g_stun_p2p_state = STUN_P2P_IDLE;
stun_map_t g_stun_map = {0};

/* ---------------- STUN 报文常量 (RFC 5389) ---------------- */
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

typedef struct
{
    char *data;
    bool dynamic;
} stun_msg_t;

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

/* ---------------- STUN 查询 ---------------- */
/* 在指定 socket 上执行一次 Binding 交换, 结果写入 out_map
 * 与 socket 生命周期解耦: stun_get_mapping 新建 socket 后调用,
 * stun_recheck_mapping 复用 P2P socket 调用 (NAT 重映射检测的关键) */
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
        ESP_LOGE(TAG, "stun query fail after retries");
        return ESP_FAIL;
    }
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
 * 返回 true = 映射发生变化 (g_stun_map 已更新为最新值) */
static bool stun_recheck_mapping(void)
{
    if (s_udp_sock < 0)
    {
        /* socket 不存在(未初始化), 退化为完整查询 */
        return stun_get_mapping() == ESP_OK;
    }

    stun_map_t new_map = {0};
    if (stun_query_on_socket(s_udp_sock, &new_map) != ESP_OK)
    {
        ESP_LOGW(TAG, "recheck query fail");
        return false;
    }

    if (new_map.ip != g_stun_map.ip || new_map.port != g_stun_map.port)
    {
        struct in_addr a = {0};
        a.s_addr = new_map.ip;
        ESP_LOGW(TAG, "nat mapping CHANGED -> %s:%u, need re-exchange", inet_ntoa(a), ntohs(new_map.port));
        g_stun_map = new_map;
        return true;
    }
    return false;
}

/* ---------------- P2P 接收任务: 阻塞收包 + 回 ACK + 业务解析 ----------------
 * 任何来自对端的合法报文(探测/ACK/业务)都会刷新 s_last_rx_tick,
 * 发送任务据此判断链路活性: 连接态下 2s 内无任何收包则判定链路失效,
 * 数据自动切回 MQTT (发送分流只认 STUN_P2P_CONNECTED) */
static void stun_p2p_rx_task(void *arg)
{
    uint8_t rxbuf[512] = {0};

    while (s_p2p_running)
    {
        if (!sock_wait_readable(s_udp_sock, 100))
        {
            continue;
        }

        struct sockaddr_in from = {0};
        socklen_t from_len = sizeof(from);
        int len = recvfrom(s_udp_sock, rxbuf, sizeof(rxbuf) - 1, 0, (struct sockaddr *)&from, &from_len);

        uint8_t type = 0;
        uint32_t seq = 0;
        if (len < STUN_P2P_HDR_LEN || !p2p_parse_hdr(rxbuf, len, &type, &seq))
        {
            continue;
        }

        /* 来源校验: 只认对端公网地址 (未配置 peer 时接受任意源并锁定) */
        if (s_peer_valid &&
            (from.sin_addr.s_addr != s_peer_addr.sin_addr.s_addr || from.sin_port != s_peer_addr.sin_port))
        {
            continue;
        }

        s_last_rx_tick = xTaskGetTickCount();

        if (type == 0)
        {
            /* 探测包: 立即应答; 首次收到对端包即代表双向可通 */
            uint8_t ack[STUN_P2P_HDR_LEN] = {0};
            p2p_build_hdr(ack, 1, seq);
            sendto(s_udp_sock, ack, sizeof(ack), 0, (struct sockaddr *)&from, sizeof(from));

            if (!s_p2p_stopped && g_stun_p2p_state != STUN_P2P_CONNECTED)
            {
                g_stun_p2p_state = STUN_P2P_CONNECTED;
                ESP_LOGI(TAG, "p2p CONNECTED (punch ok)");
            }
        }
        else if (type == 1)
        {
            /* ACK: 探测应答, 打洞成功的另一路径 */
            if (!s_p2p_stopped && g_stun_p2p_state != STUN_P2P_CONNECTED)
            {
                g_stun_p2p_state = STUN_P2P_CONNECTED;
                ESP_LOGI(TAG, "p2p CONNECTED (ack recv)");
            }
        }
        else if (type == 2 && s_parser != NULL && !s_p2p_stopped)
        {
            /* 业务 JSON */
            rxbuf[len] = 0;
            s_parser((char *)(rxbuf + STUN_P2P_HDR_LEN));
        }
    }

    vTaskDelete(NULL);
}

/* ---------------- P2P 发送任务: 探测/保活 + 业务队列 ----------------
 * 打洞期: 500ms 探测包
 * 连接期: 每 2s 发保活探测 + 检查最近 2s 是否收到对端任意报文,
 *         未收到则判定链路失效回落打洞态 (数据自动切 MQTT 兑底) */
static void stun_p2p_tx_task(void *arg)
{
    TickType_t last_punch = 0;

    while (s_p2p_running)
    {
        TickType_t now = xTaskGetTickCount();
        bool connected = (g_stun_p2p_state == STUN_P2P_CONNECTED);
        uint32_t interval = connected ? STUN_P2P_KEEPALIVE_MS : STUN_P2P_PUNCH_INTERVAL_MS;

        if (!s_p2p_stopped && s_peer_valid && now - last_punch >= pdMS_TO_TICKS(interval))
        {
            last_punch = now;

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

                stun_cmd_msg_t recheck = {
                    .cmd = STUN_CMD_RECHECK_REEXCHANGE,
                    .peer_ip = s_peer_addr.sin_addr.s_addr,
                    .peer_port = s_peer_addr.sin_port,
                };
                if (s_cmd_queue != NULL)
                {
                    xQueueSend(s_cmd_queue, &recheck, 0);
                }
            }

            uint8_t probe[STUN_P2P_HDR_LEN] = {0};
            p2p_build_hdr(probe, 0, ++s_punch_seq);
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
                        p2p_build_hdr(pkt, 2, ++s_punch_seq);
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

/* ---------------- 对外接口 ---------------- */
/* 管理任务: 串行处理异步命令 (查询/上报/打洞启动),
 * 阻塞的 STUN 查询只在本任务内发生 */
static void stun_mgr_task(void *arg)
{
    stun_cmd_msg_t cmd_msg;

    while (1)
    {
        if (xQueueReceive(s_cmd_queue, &cmd_msg, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        switch (cmd_msg.cmd)
        {
        case STUN_CMD_QUERY_REPORT:
            if (stun_get_mapping() == ESP_OK && cmd_msg.callback != NULL)
            {
                cmd_msg.callback(); /* 上报 700 等 */
            }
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
                stun_p2p_start(cmd_msg.peer_ip, cmd_msg.peer_port, cmd_msg.parser);
            }
            else
            {
                ESP_LOGE(TAG, "exchange punch: mapping fail");
            }
            break;

        case STUN_CMD_PUNCH:
            /* 映射未就绪则先查询, 再打洞 */
            if (!g_stun_map.valid)
            {
                stun_get_mapping();
            }
            if (g_stun_map.valid)
            {
                stun_p2p_start(cmd_msg.peer_ip, cmd_msg.peer_port, cmd_msg.parser);
            }
            break;

        case STUN_CMD_RECHECK_REEXCHANGE:
            /* 2s 静默触发: 复查自身映射(复用同一 socket),
             * 变化 → 重发 700 通知对端新地址 (对端收到会 update_peer 重打洞);
             * 未变 → 静默是对端问题(离线/NAT超时), 保持 PUNCHING 继续试 */
            if (stun_recheck_mapping())
            {
                if (s_report_cb != NULL)
                {
                    ESP_LOGW(TAG, "mapping changed, re-exchange via 700");
                    s_report_cb();
                }
            }
            break;

        default:
            break;
        }
    }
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
