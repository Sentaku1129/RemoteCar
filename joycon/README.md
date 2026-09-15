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

电池电量约每 1 秒采样一次。摇杆中心偏移可通过设置菜单校准，并保存到 NVS。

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
├── partitions.csv          # 分区表定义
├── main/                   # 核心应用源码
│   ├── main.c              # 程序入口，系统初始化，任务创建
│   ├── bsp_display.c       # LCD 驱动与 UI 绘制逻辑 (ST7567)
│   ├── bsp_joystick.c      # 摇杆 ADC 采集与校准
│   ├── bsp_key_fsm.c       # 按键状态机 (消抖、长按检测)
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
4.  **云端互联**:
    - 通过 HTTP 获取可绑定的车辆列表。
    - 通过 MQTT 实时发送摇杆控制数据 (JSON 格式)。
5.  **低功耗设计**: (待实现) 支持空闲自动息屏等功能。

## 📝 开发注意事项

- **LCD 驱动**: 修改 `bsp_display.c` 中的 `lcd_spi_init` 可适配不同的引脚定义。
- **摇杆校准**: 首次使用可能需要校准 ADC 范围，相关逻辑位于 `bsp_joystick.c`。
- **阿里云配置**: 请确保 `components/ali-iot` 中的三元组信息正确配置。
* For a feature request or bug report, create a [GitHub issue](https://github.com/espressif/esp-idf/issues)

We will get back to you as soon as possible.

## 📋 更新日志 (Changelog)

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
