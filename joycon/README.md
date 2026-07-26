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
