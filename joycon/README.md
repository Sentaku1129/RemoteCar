# Joycon - ESP32 遥控车控制器

这是一个基于 ESP32 的智能遥控车控制器项目。它集成了摇杆输入、LCD 显示交互、WiFi 连接以及阿里云 IoT 远程控制功能。

## 🛠 技术栈 (Tech Stack)

### 硬件环境
- **主控芯片**: Espressif ESP32 (Xtensa® Dual-Core 32-bit LX6)
- **显示设备**: ST7567 128x64 单色 LCD (SPI 接口)
- **输入设备**:
  - 双轴模拟摇杆 (ADC 采集)
  - 物理按键 (GPIO 输入)
- **通信模块**: ESP32 内置 WiFi (2.4GHz)

## 🔌 硬件资源

### LCD 接口

LCD 使用 `SPI2_HOST`，SPI 时钟为 8 MHz、SPI Mode 3，仅使用单向 MOSI：

| LCD 信号 | ESP32 GPIO | 说明 |
| --- | ---: | --- |
| SCLK | 19 | SPI 时钟 |
| SDA/MOSI | 18 | LCD 数据 |
| CS | 23 | 片选 |
| AO/DC | 21 | 命令/数据选择 |
| RST | 22 | LCD 硬件复位 |

### 模拟采集

摇杆和电池电压均使用 ADC1，12 位分辨率、12 dB 衰减。摇杆数据会归一化后用于屏幕显示和车辆控制：

| 功能 | ADC 通道 | ESP32 GPIO |
| --- | --- | ---: |
| 左摇杆 X | ADC1_CH3 | GPIO39 (SENSOR_VN) |
| 左摇杆 Y | ADC1_CH0 | GPIO36 (SENSOR_VP) |
| 右摇杆 X | ADC1_CH5 | GPIO33 |
| 右摇杆 Y | ADC1_CH7 | GPIO35 |
| 电池电压 | ADC1_CH4 | GPIO32 |

电池电压经 2 倍分压采样，约每 1 秒一次；3400~4200mV 线性映射到 0~100%（钳位与映射区间一致）。摇杆中心偏移可通过设置菜单校准，并保存到 NVS。

### 按键与提示

四个按键采用 GPIO 输入、内部上拉，低电平表示按下；GPIO4 连接蜂鸣器：

| 按键 | ESP32 GPIO | 当前用途 |
| --- | ---: | --- |
| BUTTON_0 | GPIO25 | 仪表盘中切换车辆远程灯状态 |
| BUTTON_1 | GPIO26 | 设置菜单中确认/执行当前项 |
| BUTTON_2 | GPIO14 | 当前未分配功能 |
| BUTTON_3 | GPIO27 | 仪表盘长按进入设置；菜单中返回 |
| 蜂鸣器 | GPIO4 | 按键操作提示音 |

按键状态机轮询周期为 10 ms，消抖时间为 50 ms，长按阈值为 1 s，多击间隔为 400 ms。当前应用主要使用单击、长按和菜单导航事件。

## 🎮 核心交互

### 仪表盘

- LCD 顶部显示 WiFi 状态和电池电量，下方实时显示左右摇杆位置。
- 摇杆数据在已绑定车辆时通过 MQTT 上报，控制消息包含左、右控制量和目标车辆标识。
- 按下 `BUTTON_0` 可切换车辆远程灯状态，并通过 MQTT 发送灯光控制消息。
- 长按 `BUTTON_3` 约 1 秒进入设置菜单。

### 设置菜单

- 左摇杆的横向动作和右摇杆的纵向动作分别映射为菜单上下移动。
- `BUTTON_1` 确认并执行当前菜单项；`BUTTON_3` 返回上一级，顶层菜单返回仪表盘。
- **设备查询/绑定**：通过 HTTP 获取可绑定车辆列表，选择车辆后完成绑定。
- **解绑设备**：解除当前控制器与车辆的绑定关系。
- **摇杆校准**：采集静止状态下的摇杆中心偏移并保存到 NVS。
- **重置设备**：执行设备重置流程。

### 配网与云端连接

- 未读取到有效 NVS 配置时，设备启动配网流程；控制器提供 SoftAP 和 HTTP 页面用于扫描 WiFi、提交配置及查看状态。
- WiFi 连接成功后，通过 HTTP 获取设备信息和绑定关系，再使用阿里云 IoT MQTT 建立控制链路。

## 🧩 控制逻辑

### 整体数据流

控制链路为多级流水线，任务之间通过 FreeRTOS 队列解耦，输入采集与事件分发运行在核心 0，UI 与业务处理运行在核心 1：

```mermaid
flowchart LR
    subgraph 输入采集
        A["joystick_task<br/>(10ms, 核心0, 优先级5)"]
        B["button_task<br/>(10ms, 核心0, 优先级10)"]
    end
    subgraph 事件分发
        C["read_input_value_task<br/>(50ms)"]
        D["read_joystick_value_task<br/>(50/500ms 自适应)"]
    end
    E["display_task<br/>(核心1, 状态机)"]
    F{"g_espnow_link_ok?"}
    F2{"g_stun_p2p_state<br/>== CONNECTED?"}
    G["bsp_espnow<br/>espnow_send_task"]
    G2["bsp_stun<br/>stun_tx_task"]
    H["publish_queue →<br/>mqtt_publish_task"]
    I["阿里云 IoT MQTT"]
    J["车"]

    A -->|"joycon_value_L/R<br/>全局变量"| C
    A --> C
    B -->|"key_value[] 全局数组"| C
    C -->|"input_queue"| E
    D -->|"type=2 遥控数据"| E
    E -->|"cJSON 101/201/800"| F
    F -->|"true 本地直连"| G
    G ==>|"ESP-NOW 直发"| J
    F -->|"false"| F2
    F2 -->|"true P2P 直连"| G2
    G2 ==>|"UDP 打洞直发"| J
    F2 -->|"false 云端兜底"| H
    H --> I
    I -.-> J
    G -.->|"心跳 code:100<br/>500ms/3轮超时"| F
    G2 -.->|"STUN 心跳/保活<br/>500ms 静默判定"| F2
    I -.->|"code:700 地址交换"| G2
```

### 任务一览

| 任务 | 文件 | 周期/触发 | 职责 |
| --- | --- | --- | --- |
| `joystick_task` | `bsp_joystick.c` | 10ms | 读取双摇杆 4 路 ADC 并归一化；每约 1s 读一次电池；计算摇杆虚拟按键方向 |
| `button_task` | `bsp_key_fsm.c` | 10ms | 4 按键状态机轮询（消抖/长按/多击） |
| `read_input_value_task` | `bsp_display.c` | 50ms | 将摇杆虚拟按键（200ms 节流）与按键 FSM 结果封装为 `input_event_t` 投递 `input_queue`，并联动蜂鸣器 |
| `read_joystick_value_task` | `bsp_display.c` | 50ms(本地)/500ms(云端) | 取四轴归一化值减去 NVS 偏移后组装遥控数据（type=2）入队；周期随链路自适应 |
| `display_task` | `bsp_display.c` | 事件驱动 | 仪表盘/菜单双模式状态机；组装 101/201/800 报文并按三级链路分流 |
| `espnow_recv_task` / `espnow_send_task` | `bsp_espnow.c` | 事件驱动 | ESP-NOW 收发串行化 + 心跳探测/应答；车端接收解析回调复用 `mqtt_event_process` |
| `stun_mgr_task` | `bsp_stun.c` | 5s 轮转 | STUN 命令队列串行分发（DNS/STUN 查询等阻塞操作收敛于此）；周期刷新 NAT 映射（保 TTL）；initiator 断链重发 700 重试交换 |
| `stun_rx_task` / `stun_tx_task` | `bsp_stun.c` | 事件驱动/周期 | P2P 报文收发：rx select 收包+回 ACK+业务回调；tx 探测(打洞期 500ms)/保活心跳+业务队列发送 |
| `mqtt_publish_task` | `main.c` | 队列阻塞 | 统一向 `/<ProductKey>/<DeviceName>/user/joycon` 主题 QoS1 发布，并释放动态消息内存 |
| `beep_task` | `main.c` | 队列阻塞 | 根据 `beep_queue` 消息驱动蜂鸣器（单击短鸣/长按长鸣） |

### 摇杆信号处理链

1. **ADC 采集**：ADC1 12bit + 线拟合校准，10ms 采样一次。
2. **归一化**：`(raw − 2048) / 2048`，限幅至 [-1, 1]，写入全局 `joycon_value_L/R`。
3. **偏移补偿**：发送前减去 NVS 保存的校准偏移 `joy_adjust_offset_value`（由"摇杆校准"菜单项采样 100 次取均值得到）。
4. **虚拟按键**：|x| 或 |y| 超过阈值 `0.3` 时按绝对值更大的轴判方向，得到 `上/下/左/右/空闲` 五态，仅用于菜单导航；进入菜单后有 200ms 事件节流。

### MQTT 控制协议

发布主题：`/<ProductKey>/<DeviceName>/user/joycon`（QoS 1）；订阅主题：`/<ProductKey>/<DeviceName>/user/get`。

**摇杆控制（本地链路 50ms / 云端 500ms 一帧，需已绑定车辆）**

```json
{
  "code": 101,
  "data": {
    "left":  { "x": -12, "y": 234 },
    "right": { "x": -255, "y": 5 }
  },
  "remote": "<绑定的车辆 MAC>"
}
```

四个轴均为 **-255~255 整数**（归一化值限幅后 ×255 四舍五入）。车端取 `left.y` 作油门（正=前进）、`right.x` 作转向（负=左转），带回中死区（±10）。

**车灯开关（BUTTON_0 短按触发）**

```json
{
  "code": 201,
  "data": true,
  "remote": "<绑定的车辆名>"
}
```

`data` 为翻转后的车灯状态布尔值。

### 模式切换

- `display_task` 内部维护 `disp_mode`：0 = 仪表盘（遥控），1 = 设置菜单。
- 仪表盘下长按 `BUTTON_3`（≥1s）进入菜单；菜单顶层按 `BUTTON_3` 返回仪表盘。
- 仅仪表盘模式（`disp_mode == 0`）会发送 code 101/201 控制消息；菜单模式下摇杆数据只驱动光标移动，不发车控指令。

### UI 架构

UI 采用「事件驱动状态机 + 帧缓冲局部重绘」架构，集中在 `bsp_display.c`：

```mermaid
flowchart TB
    subgraph 输入事件源
        A[read_input_value_task<br/>虚拟按键+物理按键]
        B[read_joystick_value_task<br/>type=2 遥控数据]
    end
    I[(input_queue)]
    C["display_task<br/>disp_mode 状态机<br/>核心1"]
    subgraph 渲染层
        D[draw_dashboard_screen<br/>仪表盘]
        E[draw_menu_screen<br/>多级菜单+滚动条]
        F[(lcd_frame_buffer<br/>128x64 显存)]
        G[lcd_refresh_frame<br/>SPI 互斥锁保护]
    end

    A --> I
    B --> I
    I --> C
    C -->|"disp_mode=0"| D
    C -->|"disp_mode=1"| E
    D --> F
    E --> F
    F --> G
    G --> H[ST7567 LCD]
```

**事件模型**：所有输入统一封装为 `input_event_t`（type: 0=虚拟按键 / 1=物理按键 / 2=遥控数据）入 `input_queue`，`display_task` 单点消费——UI 逻辑不直接碰 GPIO/ADC，天然线程安全。

**双模式状态机**：

| 模式 | 触发 | 渲染 | 事件处理 |
| --- | --- | --- | --- |
| 仪表盘 (0) | 默认 | 状态栏（WiFi/电池/标题）+ 双摇杆可视化 | type=2 → 组 101 发车控；按键 0 → 车灯 201；按键 3 长按 → 切菜单 |
| 菜单 (1) | 按键 3 长按 | 标题栏 + 列表 + 滚动条 | 虚拟按键上下移光标；按键 1 确认；按键 3 返回上级 |

**菜单数据结构**：`disp_menu_t` 双向链表节点（`supmenus`/`submenus` + `action` 回调 + `arg`），静态定义 `main_menu → settings_menu → check_menu` 三级；设备列表菜单 `dev_list_menu` 在 HTTP 拉取后动态填充 `action=bind_device`。

**渲染细节**：
- 帧缓冲 `lcd_frame_buffer`（128×64/8 = 1KB）先整体清零、绘制，再 `lcd_refresh_frame` 一次性 SPI 刷屏，避免撕裂；
- SPI 总线由 `lcd_spi_mutex` 互斥，DC 电平（命令/数据）在锁内切换，防止 `idle_disp_task`（HTTP 请求期间的 loading 画面）与主界面并发刷屏花屏；
- 菜单溢出时右侧绘制 3px 宽滚动条（滑块高度/位置线性映射）。

**同步反馈**：按键事件在分发时联动 `beep_queue`——单击短鸣 100ms、长按持续鸣，交互不阻塞主流程。

### 设计注意点

- **控制链路为开环**：车端不回传执行确认，遥控器凭心跳（ESP-NOW 链路）或 MQTT 连接状态判断链路健康。
- **菜单导航轴映射**：左摇杆仅取左右、右摇杆仅取上下作为菜单导航事件，与遥控使用的轴（左Y/右X）错开，避免冲突。

### 链路分级（三级自动切换）

控制指令按优先级分流：**ESP-NOW（同局域网）> STUN P2P（跨网 UDP 直连）> MQTT 云端（兜底）**。MQTT 为所有设备共享约 5 条/秒的总量限制，仅在前两级均不可用时使用。两端共用同一份 `bsp_espnow.c/h` 与 `bsp_stun.c/h`：

- **链路分流**：`display_task` 发送控制报文时经 `link_send_json()` 依次检查 `g_espnow_link_ok` → `g_stun_p2p_state == STUN_P2P_CONNECTED` → `publish_queue`。**三级链路报文格式完全一致**（JSON），车端 `mqtt_event_process` 统一解析，对链路无感知。
- **失控保护**：车端已有 3s 指令看门狗（`cmd_watchdog_feed`），ESP-NOW 与 STUN P2P 控制流同样喂狗；WiFi 断开/MQTT 断开均立即 `car_safe_stop()`。
- **失控保护（遥控器视角）**：链路健康凭心跳判断——ESP-NOW 探测 3 轮无应答、STUN P2P 保活周期内无对端报文，均立即降级回落下一级链路，控制流不中断。

#### ESP-NOW 本地直连

当遥控器与车在同一局域网（同一路由器 2.4G）时，控制指令自动切换为 ESP-NOW 直连，绕过云端与公网：

- **初始化**：绑定结构 `g_bind_remote_dev.remote` 即对端设备标识（实际为 STA MAC，由 `bind_device`/`get_binddev` 从服务器获取）。两端拿到后调用 `espnow_init(remote, role, parser)`，peer 信道设 0 自动跟随当前 STA 信道；菜单内绑定/解绑会同步启动/停止 ESP-NOW。
- **心跳探测**（`code:100`）：遥控器（INITIATOR）每 500ms 发探测包，车（RESPONDER）原样应答；连续 3 轮无应答判定链路失效，回落下一级并以 2s 周期重试本地链路。
- **发送串行化**：`esp_now_send` 非线程安全且可能返回 NO_MEM，所有发送（含心跳应答）收敛到单一发送任务队列。

#### STUN P2P 跨网直连（`bsp_stun.c`）

两端不在同一局域网时，通过 STUN 服务器发现各自的公网 UDP 映射地址，再用 MQTT 交换地址（`code:700`）并互发探测包完成 UDP 打洞，建立 P2P 直连——控制流不经过云端，无 MQTT 限流约束：

- **地址交换（code 700，经 MQTT 转发）**：双方各自向 STUN 服务器（`stun.l.google.com:19302`，RFC 5389 Binding）查询本机公网 `ip:port`，映射结果随 `{"code":700,"data":{"ip":<int>,"port":<int>},"remote":"<对端MAC>"}` 经云端转发给对端；云端按 `remote` 字段寻址。遥控器（initiator）在 `MQTT_EVENT_CONNECTED` 后发起首次交换，车（responder）开机即持有映射静默待命。
- **打洞与连通判定**：双方拿到对端地址后互发探测包（500ms 周期）；首次互通（收到探测包或其 ACK）即进入 `STUN_P2P_CONNECTED`。打洞持续失败 15s 转入静默待命。
- **NAT 自愈**：mgr 任务每 25s 复查映射（小于常见 NAT TTL 30s）保映射新鲜；发现 NAT 重映射立即重发 700 重新交换。收包侧检测到对端地址变化但 MAC 身份合法时，同样触发重新交换流程。
- **心跳与降级**：连接态每 500ms 发保活探测；一个保活周期内无对端任意报文判定链路失效，回落 MQTT 兜底并复查自身映射（映射变化则重发 700 自愈）。遥控器断链后每 5s 重发 700 重试交换。
- **报文格式**：UDP 载荷为 `12B 二进制头（magic "TPBP" + type + seq）+ payload`；type 0/1/3 为探测/ACK/复查请求（携带发送方 MAC 供身份校验），type 2 为业务 JSON（与 MQTT 报文完全一致）。
- **身份校验**：探测/复查请求携带 6B 发送方 STA MAC，接收方校验其与绑定对端一致才接受，防止无关 UDP 流量误入。
- **架构约束**：STUN 查询与 P2P 收发共用同一 UDP socket（对外端口必须一致才能打洞）；查询期间置 `s_stun_busy` 让 rx 任务让出收包权，避免 STUN 响应被 P2P 接收路径抢走。所有阻塞操作（DNS/STUN 查询）收敛在 `stun_mgr_task`，不阻塞 MQTT 事件循环。
- **限制**：对称型 NAT（Symmetric NAT）无法打洞，双方至少一端为锥形 NAT；此场景自动回落 MQTT。
- **绑定同步（code 800）**：遥控器在菜单中绑定/解绑成功后，经当前生效链路（ESP-NOW > STUN P2P > MQTT）向车发送 `{"code":800,"data":{"bind":true/false,"mac":"<遥控器MAC>","name":"<设备名>"}}`；车端收到后实时更新绑定状态——绑定则拉起 ESP-NOW 应答链路并预持 STUN 映射，解绑则安全停车并软停机 ESP-NOW 与 STUN P2P，全程免重启。反向（后台网页发起、遥控器接收）同样支持，smart-car 后台下发相同格式。模块提供 `espnow_soft_stop()`/`stun_p2p_stop()`：保留任务与队列仅停止收发，供解析回调上下文安全调用（避免在回调里删除自身任务）。
- **OTA 升级（code 600）**：后台「设备管理 → OTA」经 MQTT 下发 `{"code":600,"url":"https://..."}`，`ota_start_async()` 异步下载升级（不阻塞 MQTT 事件循环）。**600 已从绑定同步让位给 OTA**，绑定同步统一使用 800。

### 软件环境
- **开发框架**: ESP-IDF (Espressif IoT Development Framework)
- **编程语言**: C (C99/C11 Standard)
- **构建系统**: CMake + Ninja
- **操作系统**: FreeRTOS (实时操作系统)

### 关键库与组件
- **FreeRTOS**: 任务调度、队列管理 (用于输入事件和显示刷新)。
- **ESP-IDF Drivers**: SPI Master (LCD), ADC (摇杆), GPIO, WiFi Station。
- **Network Protocols**:
  - **HTTP Client**: 用于设备绑定、解绑和查询设备列表。
  - **MQTT Client**: 集成阿里云 IoT SDK，用于发布控制指令。
- **cJSON**: 用于解析 HTTP 响应和构建 MQTT JSON 消息。
- **NVS (Non-Volatile Storage)**: 用于持久化存储 WiFi 配置和设备信息。

## 📂 项目结构

```
joycon/
├── CMakeLists.txt          # 项目级构建脚本
├── sdkconfig               # 项目配置文件 (Kconfig)
├── partitions.csv          # 分区表定义 (双 OTA 分区 + spiffs)
├── main/                   # 核心应用源码
│   ├── main.c              # 程序入口，系统初始化，任务创建，MQTT/OTA 事件处理
│   ├── bsp_display.c       # LCD 驱动与 UI 绘制逻辑 (ST7567)，链路分流与绑定流程
│   ├── bsp_joystick.c      # 摇杆 ADC 采集与校准，电池电量采样
│   ├── bsp_key_fsm.c       # 按键状态机 (消抖、长按检测)
│   ├── bsp_espnow.c        # ESP-NOW 本地直连链路 (与 car 端共用同一份实现)
│   ├── bsp_stun.c          # STUN 打洞 UDP P2P 直连链路 (与 car 端共用同一份实现)
│   ├── bsp_ota.c           # MQTT 触发的固件 OTA 升级
│   ├── bsp_http.c          # HTTP 网络请求封装
│   ├── bsp_dns.c           # DNS 解析服务
│   └── include/            # 头文件
├── components/             # 自定义组件
│   └── ali-iot/            # 阿里云 IoT 连接组件
└── README.md               # 项目说明文档
```

## 🚀 编译与烧录 (Build & Flash)

本项目使用标准的 ESP-IDF 编译链路。

### 1. 环境准备
确保已安装 [ESP-IDF](https://docs.espressif.com/projects/esp-idf/zh_CN/latest/esp32/get-started/index.html) 开发环境。

### 2. 配置项目
```bash
idf.py set-target esp32
idf.py menuconfig
```
*在 menuconfig 中配置串口、WiFi 凭据等（如果项目使用了 Kconfig 自定义配置）。*

### 3. 编译
```bash
idf.py build
```

### 4. 烧录与监控
连接 ESP32 开发板，执行以下命令进行烧录并打开串口监视器：
```bash
idf.py -p PORT flash monitor
```
*(将 `PORT` 替换为实际串口号，如 `COM3` 或 `/dev/ttyUSB0`)*

## ✨ 功能特性

1.  **仪表盘模式**: 实时显示双摇杆状态、电池电量、WiFi 信号强度。
2.  **菜单系统**:
    - 支持多级菜单导航。
    - 设备绑定/解绑流程。
    - 系统设置与重置。
3.  **智能配网**: 支持通过 NVS 存储和读取 WiFi 配置。
4.  **多链路控制**:
    - 通过 HTTP 获取可绑定的车辆列表。
    - 同局域网自动 ESP-NOW 直连（50ms/20Hz 高帧率）。
    - 跨网 STUN P2P UDP 直连（打洞免云转发）。
    - MQTT 云端兜底（500ms 低帧率，避开限流）。
5.  **OTA 升级**: 后台经 MQTT 下发固件地址，设备异步下载升级（双 OTA 分区）。
6.  **低功耗设计**: (待实现) 支持空闲自动息屏等功能。

## 📝 开发注意事项

- **LCD 驱动**: 修改 `bsp_display.c` 中的 `lcd_spi_init` 可适配不同的引脚定义。
- **摇杆校准**: 首次使用可能需要校准 ADC 范围，相关逻辑位于 `bsp_joystick.c`。
- **阿里云配置**: 请确保 `components/ali-iot` 中的三元组信息正确配置。
* For a feature request or bug report, create a [GitHub issue](https://github.com/espressif/esp-idf/issues)

We will get back to you as soon as possible.

## 📋 更新日志 (Changelog)

### V1.0.2 (feature/stun-p2p)

**STUN P2P 跨网直连 + 三级链路 + 协议一致性修复。**

#### 🔴 协议与功能

- **600/800 协议码三端统一** (`car/main/main.c`)
  绑定同步从 600 迁移到 800（与遥控器 `send_bind_sync`、smart-car 后台 `_push_bind_sync` 一致）；车端原来按 600 解析导致"免重启解绑"完全失效。同时车端接入 OTA（`code 600 + url` → `ota_start_async`），与遥控器端和后台 OTA 推送格式对齐。
- **电池电量钳位区间错误** (`bsp_joystick.c`)
  下限钳位 3300mV 与映射起点 3400mV 不一致：3300~3400mV 段电量算出 **-12**，LCD 显示 "-12%" 且电量条宽度溢出为 255 画满整行。钳位改为 3400。

#### 🟠 STUN P2P 健壮性

- **车端待命时 NAT 映射不维护** (`bsp_stun.c`)
  `STUN_CMD_PUNCH(0,0)`（车端开机预持映射）不置 `s_ever_started`，mgr 周期维护被跳过：待命期间映射过期（NAT TTL ~30s），遥控器重连时交换到旧地址打洞失败。现查询型命令也开启周期维护。
- **开机 700 上报与 MQTT 连接竞态** (`joycon/main.c`)
  原在 `app_main` 里 `start_mqtt_app()` 后立即异步发 700，TLS+认证需数秒，消息发布被静默丢弃且无自愈路径。首次交换移到 `MQTT_EVENT_CONNECTED` 事件中触发。
- **STUN 查询与 P2P 收包互相偷包** (`bsp_stun.c`)
  mgr 的周期映射复查与 rx_task 在同一 UDP socket 上并发 recv，STUN 响应可能被 rx_task 抢走丢弃 → 复查失败 → `stun_get_mapping` 会 close 一个正被 select 的 socket（未定义行为）。查询期间置 `s_stun_busy`，rx_task 让出收包权。
- **initiator 静默待命时不再重试交换** (`bsp_stun.c`)
  IDLE（打洞超时待命）状态也重发 700 唤醒对端；复查命令投递加 2s 限流（命令队列深度仅 4，防挤占）。
- **P2P 链路帧率 50ms** (`bsp_display.c`)
  上报周期从仅认 `g_espnow_link_ok` 扩展到 `STUN_P2P_CONNECTED` 也走 50ms 高帧率。
- **解绑不停 STUN / 遥控器不校验对端 MAC** (`bsp_display.c`/`main.c`)
  所有解绑路径（菜单解绑、收到 800 解绑通知）补 `stun_p2p_stop()`；所有绑定路径补 `stun_set_peer_mac()` + 重新发起 700 交换。车端 800 解绑/绑定分支同步补齐 STUN 启停。

### V1.0.1

**修复了大量稳定性与安全问题。**

#### 🔴 严重 (可能导致崩溃/死锁/数据损坏)

- **`scan_uri_handler` 空指针解引用 + 重复响应** (`main.c`)
  扫描失败时缺少 `return`，随后 `strlen(body)` 对空指针解引用崩溃；同时对同一请求发送了两次 HTTP 响应。
- **`reset_timer_callback` 在 esp_timer 回调中 vTaskDelay + 空指针** (`main.c`)
  esp_timer 回调运行在定时器服务任务，禁止 `vTaskDelay`；且配网分支下 `g_mqtt_client` 为 NULL 时调用 `esp_mqtt_client_stop` 崩溃。已移除 `vTaskDelay` 并加判空。
- **`check_sys_config` nvs_close 野句柄** (`main.c`)
  `nvs_open` 失败后对未初始化的 `nvs_handle` 调用 `nvs_close`（未定义行为）。失败直接 `return`。
- **`get_bind_dev` JSON 解析失败漏掉重试** (`main.c`)
  与 `get_device_info` 不一致，解析失败后未 `goto` 重试即继续执行。
- **动态菜单 `supmenu_count` 越界** (`bsp_display.c`)
  `check_menu` 实际只有 1 个元素，`dev_list_menu[i].supmenu_count` 却写成 3，返回上级菜单时 `draw_menu_screen` 越界访问未初始化内存。
- **`check_devices` cJSON 子项空指针解引用** (`bsp_display.c`)
  `idx`/`name`/`mac` 任一缺失即解引用崩溃。
- **`bind_device` 的 `car` 字段空指针解引用** (`bsp_display.c`)

#### 🟠 并发与时序

- **DC 引脚 `io_LCD_AO` 在 SPI 互斥锁之外设置** (`bsp_display.c`)
  三个 SPI 写函数把 `gpio_set_level(io_LCD_AO,…)` 从锁外移入锁内，修复 `idle_disp_task` 与 `display_task` 并发刷屏导致的命令/数据电平交错、屏幕花屏。
- **APSTA 模式下 STA 断线不重连** (`main.c`)
  `wifi_event_handler` 中 `if (md == WIFI_MODE_APSTA) return;` 屏蔽了所有事件，导致配网分支下 STA 断线无法自动重连。改为按事件 ID 处理。

#### 🟡 缓冲区溢出 / 输入校验

- **`config_uri_handler` strcpy 溢出** (`main.c`)
  用户提交的 WiFi 配置直接 `strcpy` 进 32 字节缓冲区。改用 `snprintf`。
- **`web/dev_connect_wifi` sprintf 写 wifi_config** (`main.c`)
  改用 `snprintf` 限制到 `sizeof(wifi_config.sta.ssid)`。
- **`start_softap` ssid_len 用错变量** (`main.c`)
  `ssid_len = strlen(SOFT_AP_PSWD)` 应为 `strlen(SOFT_AP_SSID)`。
- **MQTT topic `user_malloc(64)` 泄漏** (`main.c`)
  仅用于 `subscribe` 后未释放。改为栈上局部数组。
- **`get_device_info`/`get_bind_dev` 三元组 strcpy 溢出** (`main.c`)
  改用 `snprintf`。

#### 🟢 资源 / 死代码 / 健壮性

- **`beep_task` GPIO 同时启用上拉和下拉** (`main.c`)
  输出引脚同时上下拉属硬件冲突。改为都 DISABLE。
- **`app_main` 主循环后 `printf("Hello world!")` 死代码** (`main.c`)
- **`get_device_info`/`get_bind_dev` 中 `esp_restart()` 后 `vTaskDelay` 死代码** (`main.c`)
- **`display_task` 的 `case 2` 缺 `break`** (`bsp_display.c`)
  摇杆值上报后落入 `default`。
- **`joystick_read_left/right` 未检查 ADC 返回值** (`bsp_joystick.c`)
  原用非法的 `value<0` 判断，改检查 `adc_oneshot_read` 的 `esp_err_t`。
- **`battery_read` 调用过频** (`bsp_joystick.c`)
  10ms 一次改为约 1s 一次。
- **`CMakeLists.txt` 源文件重复** (`main/CMakeLists.txt`)
  `bsp_joystick.c` / `bsp_display.c` 被列出两次，已去重。
- **队列创建竞态** (`main.c`)
  `beep_queue`/`publish_queue` 原在各任务内创建，消费者可能在创建前发送。提前到 `app_main` 统一创建。
