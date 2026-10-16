#ifndef _BSP_STUN_H_
#define _BSP_STUN_H_

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "lwip/sockets.h"

/* STUN 公网服务器 (可按需替换) */
#define STUN_SERVER_HOST   "stun.l.google.com"
#define STUN_SERVER_PORT   19302

/* P2P 探测与保活 */
#define STUN_P2P_PUNCH_INTERVAL_MS   500    /* 打洞探测周期 */
#define STUN_P2P_KEEPALIVE_MS        500    /* 连接态保活/静默判定周期 */
#define STUN_P2P_PUNCH_TIMEOUT_MS    15000  /* 打洞持续失败超过此时长 → 静默待命(车端等待遥控器重连) */
#define STUN_MGR_CYCLE_MS            5000   /* 管理任务维护周期 (initiator 重试交换节奏) */
#define STUN_MAP_REFRESH_CYCLES      5      /* 每 N 个维护周期刷新一次映射 (5×5s = 25s, 小于常见 NAT TTL 30s) */

/* P2P 数据报文头: 区分探测包与业务包, 防止无关 UDP 流量误入 */
#define STUN_P2P_MAGIC   0x54504250   /* "TPBP" (Two-way Punch Binary Protocol) */
#define STUN_P2P_HDR_LEN 12
#define STUN_P2P_MAC_LEN 6            /* 心跳/复查请求携带的本机 MAC 长度 */

/* 报文类型 (头中 type 字段) */
typedef enum
{
    STUN_P2P_TYPE_PROBE = 0,       /* 探测/心跳: 头 + 6B 本机 MAC */
    STUN_P2P_TYPE_ACK = 1,         /* 探测应答: 仅头 (回带同 seq) */
    STUN_P2P_TYPE_JSON = 2,        /* 业务: 头 + JSON 字符串 */
    STUN_P2P_TYPE_REQ_RECHECK = 3, /* 要求对方 STUN 自查映射: 头 + 6B 本机 MAC */
} stun_p2p_type_t;

/* P2P 链路状态 */
typedef enum
{
    STUN_P2P_IDLE = 0,     /* 未开始 / 对端信息未就绪 */
    STUN_P2P_PUNCHING,     /* 打洞中: 周期发探测包 */
    STUN_P2P_CONNECTED,    /* 打洞成功: 双向可通 */
    STUN_P2P_FAILED,       /* 打洞失败 (NAT 类型不允许 / 超时) */
} stun_p2p_state_t;

/* 本机公网映射 (STUN 查询结果) */
typedef struct
{
    uint32_t ip;      /* 网络字节序公网 IPv4 */
    uint16_t port;    /* 网络字节序公网端口 */
    bool valid;
} stun_map_t;

extern stun_p2p_state_t g_stun_p2p_state;
extern stun_map_t g_stun_map;

/**
 * @brief 向 STUN 服务器查询本机 UDP 公网映射 (同步, 阻塞数秒)
 * @note  需在 WiFi 连接后调用; 结果存 g_stun_map, socket 由模块持有复用
 *        (打洞要求对外端口与 STUN 查询端口一致, 因此 socket 生命周期 = 模块生命周期)
 * @return ESP_OK / 错误码
 */
esp_err_t stun_get_mapping(void);

/* ==================== 异步接口 (推荐, 不阻塞调用方) ==================== */

/* 异步命令类型 */
typedef enum
{
    STUN_CMD_INVALID = -1,       /* 内部: mgr 超时轮转标记, 不可投递 */
    STUN_CMD_QUERY_REPORT = 0,   /* 查询映射 → callback 上报 (遥控器开机) */
    STUN_CMD_EXCHANGE_PUNCH,    /* 查询映射 → callback 回发 700 → 打洞 (车端收 700) */
    STUN_CMD_PUNCH,             /* 直接打洞 (映射已就绪时; 未就绪则先查询) */
    STUN_CMD_RECHECK_REEXCHANGE, /* 2s 静默触发: 复查映射, 变化则 callback 重发 700 */
} stun_cmd_t;

/**
 * @brief 设置本机角色 (影响断链后的维护策略)
 * @param initiator true=遥控器(断链后周期重发 700 重试交换)
 *                 false=车(断链后静默待命, 只维护映射等遥控器重连)
 * @note  必须在首次 post_cmd 之前调用; 未调用时默认 false
 */
void stun_set_role(bool initiator);

/**
 * @brief 登记绑定对端的 MAC (心跳包身份校验用)
 * @param mac_str 对端 STA MAC 十六进制字符串 "AABBCCDDEEFF"
 *                (即 g_bind_remote_dev.remote)
 * @note  未登记时不校验 MAC (直接放行); 登记后心跳/复查请求
 *        携带的 MAC 不匹配则丢弃
 */
void stun_set_peer_mac(const char *mac_str);

/**
 * @brief 投递一条异步命令到 STUN 管理任务 (非阻塞)
 * @param cmd      命令类型
 * @param peer_ip  对端公网 IPv4 (网络字节序, PUNCH/EXCHANGE 用)
 * @param peer_port 对端公网端口 (网络字节序)
 * @param callback 查询成功后的回调 (在管理任务上下文执行, 如上报/回发 700; 可 NULL)
 * @param parser   P2P 业务报文解析回调 (打洞成功后收到的 JSON; 可 NULL)
 * @note  内部单任务串行处理, STUN 查询/打洞启动不会阻塞 MQTT 事件循环或 app_main
 */
esp_err_t stun_post_cmd(stun_cmd_t cmd, uint32_t peer_ip, uint16_t peer_port, void (*callback)(void), void (*parser)(const char *));

/**
 * @brief 更新对端地址并重回打洞态 (对端 NAT 重映射后的重新交换)
 * @note  收到 700 且报文映射与当前 peer 不同时调用;
 *        与 stun_p2p_start 不同: 不重建任务, 只刷新地址并重置状态
 */
esp_err_t stun_p2p_update_peer(uint32_t peer_ip, uint16_t peer_port);

/**
 * @brief 启动 P2P 打洞任务
 * @param peer_ip   对端公网 IPv4 (网络字节序)
 * @param peer_port 对端公网端口 (网络字节序)
 * @note  打洞成功后 g_stun_p2p_state = STUN_P2P_CONNECTED;
 *        内部任务同时负责接收 P2P 报文并回调 parser
 */
esp_err_t stun_p2p_start(uint32_t peer_ip, uint16_t peer_port, void (*parser)(const char *));

/**
 * @brief 停止 P2P (软停机, 保留 socket 与任务)
 */
void stun_p2p_stop(void);

/**
 * @brief 通过 P2P 链路发送一条 JSON 消息 (队列缓冲, 非阻塞)
 * @note  仅在 STUN_P2P_CONNECTED 状态实际发送; data 为堆内存时由本模块释放
 */
esp_err_t stun_p2p_send_json(char *data, bool dynamic);

#endif
