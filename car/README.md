# RemoteCar — ESP32 遥控小车固件

基于 ESP32（ESP-IDF v5.4.3）的 WiFi 遥控小车固件。后轮双电机驱动 + 前轮舵机转向，通过阿里云 IoT（MQTT）接收手柄指令，实现远程实时控制、灯光开关，并具备多重失控保护。

## 功能概览

| 功能 | 说明 |
|---|---|
| 电机驱动 | L298N 驱动两个后轮电机，独立正反转 + PWM 调速（5kHz / 8bit，占空比 0~255） |
| 转向控制 | 前轮舵机，0°~180° 对应 0.5ms~2.5ms 脉宽（50Hz），上电自动回中 |
| 灯光控制 | GPIO 直接驱动继电器，开关车灯 |
| 远程控制 | 阿里云 IoT MQTT 订阅手柄指令（`user/joycon` topic），实时控制电机/灯光 |
| 失控保护 | ① 3 秒未收到指令自动停车（esp_timer 看门狗）② WiFi 断开立即停车 ③ MQTT 断开立即停车 |
| 网络配网 | 首次上电自动创建热点（CAR_AP），内置 Web 配网页 + 强制门户（DNS 劫持 + generate_204 拦截） |
| 设备注册 | 连网后通过 HTTPS 向服务器注册设备，获取阿里云三元组（ProductKey/DeviceName/DeviceSecret）并自动连接 MQTT |

## 硬件资源占用

### GPIO 分配

| GPIO | 功能 | 驱动方式 | 外部硬件 |
|:---:|---|---|---|
| 25 | IN1 — 左电机方向 1 | 普通 GPIO 输出 | L298N IN1（10k 下拉） |
| 26 | IN2 — 左电机方向 2 | 普通 GPIO 输出 | L298N IN2（10k 下拉） |
| 27 | ENA — 左电机调速 | LEDC CH0 / TIMER_0，5kHz 8bit PWM | L298N ENA（10k 下拉） |
| 32 | IN3 — 右电机方向 1 | 普通 GPIO 输出 | L298N IN3（10k 下拉） |
| 33 | IN4 — 右电机方向 2 | 普通 GPIO 输出 | L298N IN4（10k 下拉） |
| 14 | ENB — 右电机调速 | LEDC CH1 / TIMER_0，5kHz 8bit PWM | L298N ENB（10k 下拉，抑制上电毛刺） |
| 13 | 转向舵机信号 | LEDC CH2 / TIMER_1，50Hz 14bit PWM | 舵机信号线 |
| 4 | 灯光继电器控制 | 普通 GPIO 输出（高电平吸合） | 继电器模块 IN（10k 下拉） |
| 0 | BOOT0 恢复出厂按键 | GPIO 输入，内部上拉，低电平有效 | 按键接 GND |

> 所有控制引脚均外接 10kΩ 下拉电阻，确保 ESP32 上电瞬间（GPIO 未初始化的高阻态期间）外设保持关闭状态。

### LEDC PWM 资源

| 通道 | 定时器 | 频率/精度 | 用途 |
|:---:|:---:|---|---|
| LEDC_CHANNEL_0 | LEDC_TIMER_0 | 5kHz / 8bit | ENA 左电机调速 |
| LEDC_CHANNEL_1 | LEDC_TIMER_0 | 5kHz / 8bit | ENB 右电机调速 |
| LEDC_CHANNEL_2 | LEDC_TIMER_1 | 50Hz / 14bit | 转向舵机 |

> 电机与舵机使用独立定时器，频率互不影响。ESP32 LEDC 低速模式共 8 通道 / 4 定时器，本工程占用 3 通道 / 2 定时器。

### 软件定时器（esp_timer）

| 定时器 | 类型 | 用途 |
|---|---|---|
| `g_reset_timer` | 单次 5s | 配网成功后自动重启（进入正常工作模式） |
| `g_cmd_watchdog_timer` | 单次 3s | 指令看门狗：3s 未收到手柄指令自动停车 + 舵机回中 |

### 网络资源

| 资源 | 用途 |
|---|---|
| WiFi STA | 连接路由器，接入互联网 |
| WiFi SoftAP（CAR_AP / 88888888） | 配网模式热点，最多 2 个 STA 接入 |
| HTTP Server（80 端口） | 配网页面：`/`（页面）、`/scanap`（扫 WiFi）、`/config`（提交配网）、`/status`（连接状态）、`/generate_204`（安卓强制门户检测） |
| DNS Server | 配网模式劫持所有 A 查询指向自身（强制门户） |
| HTTPS Client | 设备注册 / 获取绑定关系（`register_device` / `get_binddev`） |
| MQTT Client（阿里云 IoT，TCP/MQTT v5） | 订阅 `/{ProductKey}/{DeviceName}/user/joycon` 接收手柄指令 |

### 存储

| 存储 | 内容 |
|---|---|
| NVS（命名空间 `CAR_CONFIG`） | WiFi SSID（`wifissid`）、密码（`wifipswd`）、设备名（`devname`） |
| Flash 应用分区 | 0x180000 (1.5MB)，当前固件约 0x102000 (~1.03MB)，剩余约 33% |

## MQTT 控制协议

订阅 topic：`/{ProductKey}/{DeviceName}/user/joycon`（QoS 1）

### code 101 — 双摇杆控制

```json
{
    "code": 101,
    "data": {
        "left":  { "x": 0,   "y": 200 },
        "right": { "x": 120, "y": 0 }
    },
    "remote": ""
}
```

- **左摇杆 Y 轴**（`left.y`）：油门，**-255~255**，正值前进 / 负值后退，同时驱动两个后轮电机
- **右摇杆 X 轴**（`right.x`）：转向，**-255~255**，负值左转 / 正值右转，线性映射到舵机角度（0°~180°）
- `left.x` / `right.y` 当前未使用
- `remote`：遥控器标识，非空时校验是否为已绑定遥控器，不匹配则忽略指令；空字符串跳过校验
- 超范围自动钳位；带 ±10 摇杆死区；JSON 异常时自动停车
- 每条有效指令会重置 3 秒看门狗

### code 201 — 灯光控制

```json
{
    "code": 201,
    "data": true
}
```

- `data`: `true` 开灯 / `false` 关灯

### 典型指令组合

| left.y | right.x | 效果 |
|:---:|:---:|---|
| 255 | 0 | 全速直行 |
| -150 | 0 | 中速后退 |
| 120 | 120 | 中速前进 + 右转向 |
| 0 | -200 | 停车 + 左满舵 |
| 0 | 0 | 停止 |

> 转向由舵机完成（差速仅作用于同向前后），左满舵/右满舵角度可在 `bsp_servo.h` 中标定。

## 失控保护

```mermaid
flowchart LR
    A[手柄指令 code 101] -->|每条重置倒计时| B[3s 指令看门狗]
    B -->|超时| C[停车 + 舵机回中]
    D[WiFi 断开事件] --> C
    E[MQTT 断开事件] --> C
```

- **看门狗**：`esp_timer_is_active()` + `esp_timer_restart()` 实现"运行中重置"，注意不能对已 armed 定时器重复 `esp_timer_start_once()`（返回 `ESP_ERR_INVALID_STATE` 且不重置计时）
- **停车动作**：PWM 占空比归零 + 方向引脚拉低（滑行停止）+ 舵机回中
- 灯光状态在断连后保持不变（非运动部件）

## 代码结构

```
car/
├── CMakeLists.txt            # 工程入口
├── partitions.csv            # 分区表
├── sdkconfig                 # 项目配置
├── components/
│   └── ali-iot/              # 阿里云 IoT SDK（三元组签名）
└── main/
    ├── CMakeLists.txt
    ├── main.c                # 主逻辑：配网/WiFi/注册/MQTT/失控保护
    ├── bsp_motor.c/.h        # L298N 双电机驱动（GPIO 方向 + LEDC PWM）
    ├── bsp_servo.c/.h        # 转向舵机驱动（LEDC 50Hz）
    ├── bsp_light.c/.h        # 灯光继电器驱动（GPIO）
    ├── bsp_dns.c/.h          # DNS 服务器（配网强制门户）
    ├── bsp_http.c/.h         # HTTPS 客户端封装
    ├── include/
    │   └── bsp_config.h      # 全局配置/版本号/NVS 键名
    └── res/
        └── root.html         # 配网网页（嵌入固件）
```

## 模块接口速查

### bsp_motor

```c
void bsp_motor_init(void);                                  // 初始化（停止状态）
void bsp_motor_set_speed(motor_id_t id, uint8_t speed);     // 单电机速度 0~255
void bsp_motor_set_dir(motor_id_t id, motor_dir_t dir);     // 单电机方向
void bsp_motor_set(motor_id_t id, int speed);               // 带符号速度 -255~255
void car_run(car_dir_t dir, uint8_t speed);                 // 整车控制（舵机转向）
void car_stop(void);                                        // 滑行停止
void car_brake(void);                                       // 刹车（桥臂短路制动）
```

### bsp_servo

```c
void bsp_servo_init(void);                       // 初始化并回中（90°）
void bsp_servo_set_angle(int angle);             // 0~180°
void bsp_servo_set_pulse_us(uint32_t us);        // 500~2500us（精细标定用）
```

### bsp_light

```c
void bsp_light_init(void);   // 默认关灯
void bsp_light_set(bool on); // true 开 / false 关
bool bsp_light_get(void);    // 读当前状态
```

## 构建与烧录

```bash
idf.py build                # 编译
idf.py -p COMx flash        # 烧录
idf.py -p COMx monitor      # 串口监视
```

VS Code + ESP-IDF 扩展：使用 `ESP-IDF: Build` / `ESP-IDF: Flash` / `ESP-IDF: Monitor` 命令。

## 使用流程

1. 首次上电 → 设备创建热点 **CAR_AP**（密码 `88888888`）
2. 手机连接该热点，自动弹出（或浏览器打开任意网址）配网页
3. 选择家庭 WiFi、输入密码和设备名，提交
4. 设备连网成功后自动保存配置并重启（5s）
5. 重启后自动向服务器注册、获取三元组、连接阿里云 MQTT
6. 手柄端通过 `user/joycon` topic 下发 code 101/201 控制小车

## 恢复出厂设置

设备**运行期间任意时刻**按住 **BOOT0（GPIO0）** 按键 **3 秒**，固件执行以下善后动作后清除 NVS 并重启：

1. 停车 + 舵机回中 + 关灯
2. 停止 MQTT 客户端、断开 WiFi
3. 擦除 NVS（WiFi SSID / 密码 / 设备名）
4. 重启 → 自动进入配网模式

- BOOT0 低电平有效（按键另一端接 GND），GPIO0 内部上拉，50ms 采样消抖
- 只清除 NVS 配置，不擦除固件和 Flash 分区
- 复位瞬间按住 GPIO0 会进入 ROM 下载模式（硬件行为，与固件无关）；恢复出厂请在系统启动完成后操作

## 标定与调整

| 项目 | 位置 | 说明 |
|---|---|---|
| 左/右满舵角度 | `bsp_servo.h` → `STEER_LEFT_ANGLE` / `STEER_RIGHT_ANGLE` | 方向装反就互换两个宏 |
| 舵机脉宽范围 | `bsp_servo.h` → `SERVO_MIN_PULSE_US` / `SERVO_MAX_PULSE_US` | 按舵机实际规格微调 |
| 电机 PWM 频率 | `bsp_motor.h` → `MOTOR_PWM_FREQ_HZ` | 默认 5kHz |
| 看门狗超时 | `main.c` → `CMD_WATCHDOG_TIMEOUT_US` | 默认 3s |
| 摇杆死区 | `main.c` → `JOY_DEADZONE` | 默认 ±10，消除回中抖动 |
| 配网热点 | `bsp_config.h` → `SOFT_AP_SSID` / `SOFT_AP_PSWD` | — |
