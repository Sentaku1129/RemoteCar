# RemoteCar — ESP32 远程遥控车系统

一套完整的"遥控器 ↔ 云端 ↔ 小车"远程遥控车系统：

| 子项目 | 角色 | 技术栈 |
|---|---|---|
| [`joycon/`](joycon/README.md) | 遥控端（手柄） | ESP32-WROVER-IE-N8R8 + ESP-IDF v5.4.3 |
| [`car/`](car/README.md) | 小车端（接收端） | ESP32-WROVER-IE-N8R8 + ESP-IDF v5.4.3 |
| [`smart-car/`](smart-car/README.md) | web 服务端 | Python Flask + SQLite + 阿里云 IoT（含管理后台） |

```mermaid
flowchart LR
    J["遥控器 joycon<br/>ESP32 + 双摇杆 + ST7567 LCD"]
    C["小车 car<br/>ESP32 + L298N 电机 + 舵机 + 继电器"]
    S["服务端 smart-car<br/>Flask + SQLite + 管理后台"]
    A["阿里云 IoT<br/>(MQTT + 云产品流转)"]
    U["管理员浏览器<br/>/admin 后台"]

    J -- "HTTPS 注册/绑定/解绑/查询" --> S
    C -- "HTTPS 注册/绑定查询" --> S
    S -- "API 注册设备" --> A
    A -- "AMQP 设备上下线通知" --> S
    J -- "MQTT 发布 joycon topic<br/>code 101 电机 / 201 灯光" --> A
    A -- "云产品流转" --> C
    U -- "设备管理/审计" --> S
```

### 遥控全链路时序

```mermaid
sequenceDiagram
    participant J as 遥控端 joycon
    participant A as 阿里云 IoT
    participant C as 小车端 car

    Note over J,C: 前提：两端均已完成配网、注册并连接 MQTT

    loop 摇杆操作期间
        J->>A: 发布 user/joycon {"code":101,"data":{"left":..,"right":..}}
        J->>A: 发布 user/joycon {"code":201,"data":true/false}（按键触发）
        A->>C: 云产品流转推送指令
        C->>C: 解析 JSON → 电机/灯光控制
        C->>C: 重置 3s 指令看门狗
    end

    alt 3 秒无指令 / WiFi 断开 / MQTT 断开
        A--xC: 指令中断
        C->>C: 失控保护 → 停车 + 舵机回中（灯光保持）
    end
```

## web服务端

### 项目技术栈

1. python flask实现后端接口
    1. 注册接口：实现设备的查询或阿里云MQTT注册，返回设备三元组信息
    2. 未绑定小车端查询接口：由遥控端发起，查询当前存在哪些小车未被绑定
    3. 绑定接口：由遥控端发起，绑定一台小车端
    4. 解绑接口：由遥控端发起，解绑当前绑定小车
2. sqlite构成数据库数据存储
    1. 主要字段为设备id， 设备mac地址，设备类型，绑定设备，MQTT三元组(ProductKey、DeviceName、DeviceSecret)
    2. 设备类型定义为1：遥控端，2：接收端
3. 基于阿里云MQTT云产品流转
4. 管理后台（`/admin`）：设备总览、绑定管理、批量操作、云端在线状态查询、操作审计日志；挑战-响应登录（明文密码不出浏览器）
5. 设备在线状态：AMQP/STOMP 订阅阿里云设备上下线消息实时维护（`AMQP_ENABLED` 可关闭，含乱序过滤防误判离线）
6. 分层应用包 `app/`：config（.env 加载校验）/ logger / auth（PBKDF2）/ database（连接池）/ aliyun / amqp / admin / tools

### 设备注册时序（/register_device）

```mermaid
sequenceDiagram
    participant D as 设备（遥控端/小车端）
    participant S as Flask 服务端
    participant DB as SQLite
    participant A as 阿里云 IoT

    D->>S: POST /register_device {mac, type, name}
    S->>DB: 按 mac 查询设备
    alt 已注册
        S->>DB: 更新设备名称/类型
        DB-->>S: 原三元组
        S-->>D: 200 {DeviceName, DeviceSecret, ProductKey}
    else 未注册
        S->>A: 调用 IoT API 注册设备
        A-->>S: 新三元组
        S->>DB: 设备入库
        S-->>D: 200 {DeviceName, DeviceSecret, ProductKey}
    end
    Note over D,A: 设备拿到三元组后即可连接阿里云 MQTT
```

### 服务端接口

服务端默认监听 `0.0.0.0:5001`（见 `smart-car/main.py`），设备端通过 `bsp_config.h` 中的 `HTTPS_HOST`（当前 `https://smart-car.sentaku.trade`）访问。

| 接口 | 方法 | 发起方 | 请求 JSON | 说明 |
|---|:---:|---|---|---|
| `/register_device` | POST | 遥控端/小车端 | `{"mac": "...", "type": 1\|2, "name": "..."}` | 设备注册/更新，返回 MQTT 三元组；已注册则更新名称后返回原三元组 |
| `/check_devices` | GET/POST | 遥控端 | — | 查询所有未绑定小车（type=2），返回 `[{idx, mac, name}]` |
| `/bind_device` | POST | 遥控端 | `{"mac": "...", "car": "..."}` | 绑定指定小车 |
| `/unbind_device` | POST | 遥控端 | `{"mac": "..."}` | 解绑当前绑定小车 |
| `/get_binddev` | GET/POST | 遥控端/小车端 | `{"mac": "..."}`（GET 用 `?mac=`） | 查询自身绑定对端；已绑定返回 `remote`，未绑定无字段，设备不存在 `success:false`（响应按固件 256 字节缓冲精简） |

> 配置 `.env` 的 `API_KEY` 后，上表业务接口需携带请求头 `X-Api-Key`；未配置则放行（开发模式）。

## 遥控端

### 硬件资源

> ESP32-WROVER-IE-N8R8作为主控，16*16mm摇杆两个分别作为左右摇杆，ST7567的128*64屏幕显示

1. ESP32-WROVER-IE
    1. 左右摇杆

        ```c
        #define LEFT_X_CHANNEL      ADC1_CHANNEL_3  // GPIO36 (SENSOR_VN)
        #define LEFT_Y_CHANNEL      ADC1_CHANNEL_0  // GPIO39 (SENSOR_VP)
        #define RIGHT_X_CHANNEL     ADC1_CHANNEL_5  // GPIO33
        #define RIGHT_Y_CHANNEL     ADC1_CHANNEL_7  // GPIO35
        ```

        1. SENSOR_VN(GPIO_NUM_36): 左摇杆X轴，ADC1通道3
        2. SENSOR_VP(GPIO_NUM_39): 左摇杆Y轴，ADC1通道0
        3. GPIO_NUM_33: 右摇杆X轴，ADC1通道5
        4. GPIO_NUM_35: 右摇杆Y轴，ADC1通道7
    2. 电池

        ```c
        #define BATTERY_CHANNEL     ADC1_CHANNEL_4  // GPIO32
        ```

        1. GPIO_NUM_32: 电池电压采集，ADC1通道4
    3. 按键

        ```c
        #define BUTTON_0    GPIO_NUM_25
        #define BUTTON_1    GPIO_NUM_26
        #define BUTTON_2    GPIO_NUM_14
        #define BUTTON_3    GPIO_NUM_27
        ```

        1. GPIO_NUM_25: 按键0
        2. GPIO_NUM_26: 按键1
        3. GPIO_NUM_14: 按键2
        4. GPIO_NUM_27: 按键3
    4. 蜂鸣器

        ```c
        #define BEEP_GPIO GPIO_NUM_4
        ```

        1. GPIO_NUM_4: 蜂鸣器
2. ST7567

    ```c
    #define io_LCD_CS     23  //LCD_CS      LCD片选
    #define io_LCD_RST    22  //LCD_RES     LCD复位
    #define io_LCD_AO     21  //LCD_AO      LCD模式选择 命令模式或者数据模式
    #define io_LCD_SCLK   19  //LCD_SCLK    LCD时钟
    #define io_LCD_SDA    18  //LCD_SDA     LCD数据
    ```

### 功能流程

1. 分别构建电池电量采集任务、蜂鸣器工作任务、摇杆控制ADC采集任务、按键任务、屏幕显示任务、控制任务
    1. 电量采集任务：通过ADC采集计算电压，测得ADC电压是通过两个10K电阻分压电池电压得到的分压值，通过全局变量进行记录电压；中间通过平滑滤波处理电压值
    2. 蜂鸣器工作任务：通过队列接收处理按键状态读取任务发送的队列消息，进行按键按下指示
    3. 按键任务：通过按键状态机库，实现按键的按下、多次按下、长按、松开状态的读取切换并配套实现功能
    4. 摇杆ADC采集任务，通过ADC采集任务随时更新摇杆状态，并平滑滤波处理，防止异常抖动
    5. 屏幕显示任务：默认显示设备摇杆值和摇杆动画，当前远程控制车辆名；长按按键进入设置界面，设置界面功能为绑定车辆或解绑车辆，如果绑定了车辆，则显示页面显示解绑当前车辆，下面显示当前车名，然后下面显示YES、NO进行选择；如果未绑定车辆，则通过接口查询当前未绑定车辆的车名，在查询期间显示查询中，下方显示转圈画面，如果查询到了，则展示Car List，展示车名，下方显示YES、NO,然后选择车辆确认。
    6. 控制任务：如果配置了控制车辆，则将定时采集设备数据上传到MQTT

### 任务结构与数据流

```mermaid
flowchart LR
    subgraph 输入
        J1["摇杆 ADC 采集<br/>joystick_task"]
        K1["按键状态机<br/>button_task"]
        B1["电池电压采集<br/>（10k 分压 + 平滑滤波）"]
    end
    subgraph 处理
        Q1[["beep_queue"]]
        Q2[["publish_queue"]]
        D1["屏幕显示任务<br/>display_task<br/>ST7567 LCD"]
    end
    subgraph 输出
        P1["蜂鸣器任务<br/>beep_task"]
        M1["MQTT 发布任务<br/>mqtt_publish_task"]
    end

    J1 -- 摇杆值（全局变量） --> D1
    J1 -- 归一化虚拟按键 --> D1
    K1 -- 按键事件 --> Q1
    Q1 --> P1
    K1 -- 菜单导航/确认 --> D1
    B1 -- 电压值（全局变量） --> D1
    J1 -- 控制量 --> Q2
    K1 -- 灯光指令 BUTTON_0 --> Q2
    Q2 -- code 101/201 --> M1
    M1 -- "user/joycon topic" --> CLOUD["阿里云 IoT"]
```

### 屏幕界面状态机

```mermaid
stateDiagram-v2
    [*] --> 仪表盘
    仪表盘 --> 设置菜单: BUTTON_3 长按 1s
    设置菜单 --> 设备查询: 确认
    设置菜单 --> 解绑设备: 确认
    设置菜单 --> 仪表盘: BUTTON_3 返回
    设备查询 --> 查询中: /check_devices 请求中
    查询中 --> Car列表: 查询成功（转圈动画结束）
    Car列表 --> 绑定确认: 选中车辆
    绑定确认 --> 设置菜单: YES 确认绑定 / NO 取消
    解绑设备 --> 设置菜单: YES 确认解绑 / NO 取消
```

### 遥控器TOPIC

- /ProductKey/DeviceName/user/joycon

#### 摇杆code

```json
{
    "code":101,
    "data":{
        "left":-255,
        "right":255
    }
}
```

- `left` / `right`：左右电机速度，范围 **-255 ~ 255**（正=前进，负=后退，0=停止）

#### 灯光code

```json
{
    "code":201,
    "data":true
}
```

- `data`：`true` 开灯 / `false` 关灯

## 小车端

> 基于ESP32-WROVER-IE-N8R8, H桥控制有刷电机，GPIO控制LED开关

### 硬件资源

1. ESP32-WROVER-IE
    1. 电机驱动（L298N，引脚均外接10k下拉，确保上电高阻态期间可靠关闭）

        ```c
        #define L298N_IN1_GPIO      25      /* 左电机方向 1 */
        #define L298N_IN2_GPIO      26      /* 左电机方向 2 */
        #define L298N_ENA_GPIO      27      /* 左电机使能/调速 PWM */
        #define L298N_IN3_GPIO      32      /* 右电机方向 1 */
        #define L298N_IN4_GPIO      33      /* 右电机方向 2 */
        #define L298N_ENB_GPIO      14      /* 右电机使能/调速 PWM */
        ```

        1. GPIO_NUM_25: 左电机方向 1（IN1）
        2. GPIO_NUM_26: 左电机方向 2（IN2）
        3. GPIO_NUM_27: 左电机调速 PWM（ENA，5kHz/8bit）
        4. GPIO_NUM_32: 右电机方向 1（IN3）
        5. GPIO_NUM_33: 右电机方向 2（IN4）
        6. GPIO_NUM_14: 右电机调速 PWM（ENB，5kHz/8bit）
    2. 转向舵机（LEDC 50Hz/14bit，0°~180° 对应 0.5ms~2.5ms）

        ```c
        #define SERVO_PWM_GPIO      13      /* 转向舵机信号 */
        ```

        1. GPIO_NUM_13: 前轮转向舵机，上电自动回中（90°）
    3. 灯光继电器

        ```c
        #define LIGHT_GPIO          4       /* 灯光继电器控制，高电平吸合 */
        ```

        1. GPIO_NUM_4: 车灯继电器（10k 下拉）
2. LEDC PWM 资源

    | 通道 | 定时器 | 频率/精度 | 用途 |
    |:---:|:---:|---|---|
    | LEDC_CHANNEL_0 | LEDC_TIMER_0 | 5kHz / 8bit | ENA 左电机调速 |
    | LEDC_CHANNEL_1 | LEDC_TIMER_0 | 5kHz / 8bit | ENB 右电机调速 |
    | LEDC_CHANNEL_2 | LEDC_TIMER_1 | 50Hz / 14bit | 转向舵机 |

    > 电机与舵机使用独立定时器，频率互不影响。

### 功能流程

1. 上电流程：无 WiFi 配置时创建热点 **CAR_AP**（密码 `88888888`），内置 Web 配网页 + 强制门户（DNS 劫持 + generate_204 拦截）；连网成功后配置存入 NVS 并自动重启
2. 设备注册：通过 HTTPS 调用 `/register_device` 获取阿里云三元组，自动连接 MQTT 并订阅手柄指令 topic
3. 指令处理：解析 `user/joycon` topic 的 JSON（code 101 电机 / 201 灯光），超范围自动钳位，JSON 异常自动停车
4. 失控保护：
    1. 3 秒未收到指令自动停车 + 舵机回中（esp_timer 指令看门狗，每条有效指令重置倒计时）
    2. WiFi 断开立即停车
    3. MQTT 断开立即停车

### 上电启动流程

```mermaid
flowchart TD
    A[上电] --> B{NVS 中存在<br/>WiFi 配置?}
    B -- 否 --> C[SoftAP 模式<br/>热点 CAR_AP / 88888888]
    C --> D[启动 HTTP 服务器<br/>+ DNS 劫持强制门户]
    D --> E[用户提交 WiFi 配置]
    E --> F[连接 STA + 配置存 NVS]
    F -- 连接成功 --> G[5s 后自动重启<br/>g_reset_timer]
    B -- 是 --> H[STA 模式连接 WiFi]
    G --> H
    H --> I[get_device_info<br/>POST /register_device 获取三元组]
    I --> J[get_bind_dev<br/>POST /get_binddev 查询绑定对端<br/>已绑定→恢复 remote / 不存在→清空绑定]
    J --> K[连接阿里云 MQTT<br/>订阅 user/joycon topic]
    K --> L[进入遥控待命状态]
```

### 指令处理与失控保护

```mermaid
flowchart TD
    M[[MQTT 收到消息<br/>user/joycon topic]] --> N{JSON 解析<br/>成功?}
    N -- 否 --> STOP1[自动停车]
    N -- 是 --> O{code?}
    O -- 101 --> P[读 left/right<br/>钳位 -255~255]
    P --> Q[bsp_motor_set<br/>左右电机速度]
    O -- 201 --> R[data: true/false]
    R --> S[bsp_light_set 开/关灯]
    P --> T[esp_timer_restart<br/>重置 3s 指令看门狗]
    R --> T

    U["3s 看门狗超时<br/>（未收到任何指令）"] --> STOP2[停车 + 舵机回中]
    V[WiFi 断开事件] --> STOP2
    W[MQTT 断开事件] --> STOP2

    subgraph 停车动作
        STOP2
        STOP1
    end
    STOP2 --> X[PWM 归零 + 方向引脚拉低<br/>灯光状态保持]
    STOP1 --> X
```

> 停车动作为 PWM 占空比归零 + 方向引脚拉低（滑行停止）+ 舵机回中；灯光状态断连后保持。

## 快速开始

### 服务端（smart-car）

```bash
cd smart-car
pip install -r requirements.txt
cp .env.example .env     # Windows: copy .env.example .env，填入阿里云凭证
python main.py           # 监听 0.0.0.0:5001；管理后台 /admin（默认 admin/admin123）
```

`.env` 主要变量（完整列表见 [`smart-car/README.md`](smart-car/README.md)）：

| 变量 | 必填 | 说明 |
|---|:---:|---|
| `ALI_ACCESS_KEY_ID` / `ALI_ACCESS_KEY_SECRET` | ✅ | 阿里云 RAM 凭证（**敏感信息，勿提交仓库**） |
| `ALI_IOT_INSTANCE_ID` / `ALI_PRODUCT_KEY` | ✅ | IoT 企业版实例 ID / 产品 ProductKey |
| `ADMIN_USER` / `ADMIN_PASSWORD` | | 管理后台账号，默认 `admin / admin123`（生产必改） |
| `ADMIN_PASSWORD_HASH` | | PBKDF2 哈希（推荐，优先于明文密码） |
| `FLASK_SECRET_KEY` | | Flask 会话密钥，生产必换随机串 |
| `API_KEY` | | 配置后业务接口需携带 `X-Api-Key` 请求头 |
| `DATABASE_PATH` | | SQLite 路径，默认 `data/remote_car.db` |

### 小车端（car）与遥控端（joycon）

```bash
idf.py build                 # 编译
idf.py -p COMx flash         # 烧录
idf.py -p COMx monitor       # 串口监视
```

| 组件 | 版本/型号 |
|---|---|
| ESP-IDF | v5.4.3（目标芯片 esp32） |
| Python | 3.11+（服务端） |
| 主控 | ESP32-WROVER-IE-N8R8 |

更详细的驱动接口、标定参数、菜单交互说明见各自子目录 README：
- [`car/README.md`](car/README.md) — 引脚表、失控保护流程、标定项
- [`joycon/README.md`](joycon/README.md) — LCD 交互、菜单流程、按键状态机
- [`smart-car/README.md`](smart-car/README.md) — 服务端部署

## 仓库结构

```
RemoteCar/
├── README.md                # 本文件：系统总览
├── .gitignore
├── car/                     # 小车端固件（ESP-IDF）
│   ├── main/
│   │   ├── main.c           # 配网/WiFi/注册/MQTT/失控保护
│   │   ├── bsp_motor.c      # L298N 双电机（GPIO 方向 + LEDC PWM）
│   │   ├── bsp_servo.c      # 转向舵机（LEDC 50Hz）
│   │   ├── bsp_light.c      # 灯光继电器（GPIO）
│   │   ├── bsp_dns.c        # DNS 劫持（强制门户）
│   │   ├── bsp_http.c       # HTTPS 客户端
│   │   └── res/root.html    # 配网网页（嵌入固件）
│   └── components/ali-iot/  # 阿里云 MQTT 签名组件
├── joycon/                  # 遥控端固件（ESP-IDF）
│   ├── main/
│   │   ├── main.c           # 任务创建/网络/MQTT
│   │   ├── bsp_display.c    # ST7567 LCD 驱动与 UI
│   │   ├── bsp_joystick.c   # 双摇杆 ADC 采集/校准
│   │   ├── bsp_key_fsm.c    # 按键状态机
│   │   ├── bsp_dns.c / bsp_http.c
│   │   └── res/root.html
│   └── components/ali-iot/
└── smart-car/               # web 服务端（Flask）
    ├── main.py              # 服务入口：注册/查询/绑定/解绑路由
    ├── app/                 # 应用包（分层结构）
    │   ├── config.py        # .env 配置加载/校验（路径锚定项目根）
    │   ├── logger.py        # 统一日志（控制台+文件轮转）
    │   ├── auth.py          # 密码哈希 + 挑战-响应登录
    │   ├── database.py      # SQLite 连接池 + devices/admin_logs 表
    │   ├── aliyun.py        # 阿里云 IoT OpenAPI（注册/删除/状态）
    │   ├── amqp.py          # 设备上下线 STOMP 订阅
    │   ├── admin/           # 设备管理后台（页面+API+审计）
    │   └── tools/backup.py  # 数据库备份/恢复/升级工具
    ├── simulator/           # 设备端模拟器（:8080，配网联调）
    ├── .env.example         # 环境变量模板（.env 不入库）
    ├── database_config.json # 备份工具的非敏感配置
    ├── data/                # 运行时数据库（不入库）
    ├── backups/ · logs/     # 备份与日志（不入库）
    └── requirements.txt
```

## 部署提示

- 服务端部署地址需与固件中 `HTTPS_HOST`（`bsp_config.h`）一致
- 阿里云 IoT 需开启**云产品流转**，将遥控端的 `user/joycon` topic 数据转发至对应小车
- 在线状态需在阿里云控制台为消费组订阅「设备状态变化通知」（`AMQP_ENABLED` 可关闭）
- 凭证 `.env`、数据库 `data/`、备份 `backups/`、日志 `logs/` 均不入 git，仓库只提交 `.env.example` 模板
- 生产部署：修改管理后台默认密码、设置 `FLASK_SECRET_KEY` 与 `API_KEY`，并改用 gunicorn/uWSGI（关闭 debug）
