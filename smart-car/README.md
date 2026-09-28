# 智能小车服务端 (Smart Car Server)

本项目是一个基于 Python Flask 框架开发的智能小车（遥控车）后端服务系统。它集成了阿里云物联网平台 (Aliyun IoT) 进行设备注册与管理，使用 SQLite 作为轻量级数据存储方案，实现**遥控器与小车的设备注册、双向绑定/解绑、设备查询**等核心业务，并附带一个用于模拟小车设备端配网行为的 Simulator（模拟器）。

## 🏗 系统架构

```mermaid
flowchart LR
    subgraph 设备端
        RC[遥控器<br/>type=1]
        CAR[小车<br/>type=2]
        SIM[Simulator 模拟器<br/>:8080]
    end

    subgraph 服务端["服务端 main.py :5001"]
        FLASK[Flask HTTP 接口]
        DB[(SQLite<br/>remote_car.db)]
        ALI[AliMQTT<br/>阿里云 IoT SDK]
    end

    RC -- HTTP 注册/绑定 --> FLASK
    CAR -- HTTP 注册/绑定 --> FLASK
    SIM -. 模拟设备配网 .-> CAR
    FLASK --> DB
    FLASK -- 首次注册时调用 --> ALI
    ALI -- RegisterDevice --> CLOUD[阿里云 IoT 平台<br/>iot.cn-shanghai]
```

- 设备（遥控器/小车）首次上线时通过 HTTP 接口向服务端注册，服务端调用阿里云 IoT API 完成云端注册并将三元组（ProductKey / DeviceName / DeviceSecret）落库；
- 遥控器与小车通过绑定接口在数据库中互相记录对方的 MAC（`remote` 字段），实现双向绑定；
- Simulator 用于在真实小车硬件未就绪时，模拟设备端的 WiFi 配网页面与扫描/OTA 接口，便于前端/固件联调。

## 📁 目录结构

```
smart-car/
├── main.py                     # 服务入口（唯一根级代码文件）
├── app/                        # 应用包（按职责分层）
│   ├── __init__.py
│   ├── config.py               # 统一配置（.env 加载、校验、路径锚定项目根）
│   ├── logger.py               # 日志（控制台+文件轮转）
│   ├── auth.py                 # 密码哈希 + 登录挑战-响应
│   ├── database.py             # 设备数据库（连接池 + devices/admin_logs 表）
│   ├── aliyun.py               # 阿里云 IoT OpenAPI 客户端（注册/删除/状态）
│   ├── amqp.py                 # 设备上下线 STOMP 订阅（含 417 乱序过滤）
│   ├── admin/                  # 设备管理后台蓝图
│   │   ├── __init__.py         # 页面 + API + 登录鉴权 + 审计
│   │   └── templates/          # Jinja2 页面（login/dashboard/devices/detail/logs）
│   └── tools/
│       └── backup.py           # 数据库备份/恢复/升级工具
├── simulator/                  # 设备端模拟器（独立子系统）
│   ├── main.py                 # 模拟小车配网服务（:8080）
│   └── root.html               # WiFi 配网页面
├── .env / .env.example         # 环境变量配置/模板
├── database_config.json        # 备份工具的非敏感配置（升级开关/备份目录）
├── data/                       # 数据目录（运行时生成）
│   └── remote_car.db           # SQLite 数据库（含 WAL 文件）
├── backups/                    # 数据库备份目录
├── logs/                       # 运行日志（按大小轮转）
└── requirements.txt / README.md / .gitignore
```

> 路径说明：`.env`、数据库（`data/`）、日志、备份目录均锚定到项目根（`app/config.py` 的 `BASE_DIR`），
> **从任意工作目录启动均能正确定位**。数据库路径由 `.env` 的 `DATABASE_PATH` 控制，默认 `data/remote_car.db`。
> 旧文件对照：`config.py→app/config.py`、`app_logger.py→app/logger.py`、`auth_utility.py→app/auth.py`、
> `smart_car_database.py→app/database.py`、`smart_car_mqtt.py→app/aliyun.py`、`smart_car_amqp.py→app/amqp.py`、`database_backup.py→app/tools/backup.py`。

## 🛠 技术栈

- **语言**: Python 3.11+
- **Web 框架**: Flask（服务端 `:5001`，模拟器 `:8080`）
- **云平台**: 阿里云 IoT（`alibabacloud-iot20180120` SDK，接入点 `iot.cn-shanghai.aliyuncs.com`）
- **数据库**: SQLite（`sqlite3` 标准库 + 自实现线程连接池）
- **并发模型**: Flask 多线程处理请求，数据库使用 `Queue` 连接池（默认 10 连接）+ `threading.local` 线程绑定

## 📦 环境要求

| 组件 | 版本 | 备注 |
| :--- | :--- | :--- |
| Python | 3.11+ | 推荐使用 3.11 或更高版本 |
| Flask | 3.1.0 | Web 服务框架 |
| alibabacloud-iot20180120 | 5.1.0 | 阿里云 IoT SDK（会连带安装 credentials / tea-openapi / tea-util） |

## 🚀 快速开始

### 1. 安装依赖

确保您已安装 Python 3.11+ 环境，然后在项目根目录下运行以下命令安装所需库：

```bash
pip install -r requirements.txt
```

### 2. 配置说明（环境变量 / .env）

配置已从 `config.json` 迁移到 `.env` 文件，由 `config.py` 统一加载。优先级：**进程环境变量 > `.env` 文件 > 默认值**。

首次使用请复制模板并填写：

```bash
cp .env.example .env    # Windows: copy .env.example .env
```

#### 环境变量一览

| 变量 | 必填 | 说明 |
| :--- | :--- | :--- |
| `ALI_ACCESS_KEY_ID` | ✅ | 阿里云 AccessKey ID |
| `ALI_ACCESS_KEY_SECRET` | ✅ | 阿里云 AccessKey Secret ⚠️ 严禁提交仓库 |
| `ALI_IOT_INSTANCE_ID` | ✅ | IoT 企业版实例 ID |
| `ALI_PRODUCT_KEY` | ✅ | 设备所属产品的 ProductKey |
| `ALI_IOT_ENDPOINT` |  | IoT 接入点，默认 `iot.cn-shanghai.aliyuncs.com` |
| `DEFAULT_GROUP_ID` |  | 默认分组 ID（预留） |
| `AMQP_CLIENT_ID` |  | AMQP 客户端标识（预留） |
| `ADMIN_USER` |  | 管理后台账号，默认 `admin` |
| `ADMIN_PASSWORD` |  | 管理后台密码，默认 `admin123`，生产必须修改 |
| `FLASK_SECRET_KEY` |  | Flask 会话密钥，生产必须换随机长字符串 |
| `DATABASE_PATH` |  | SQLite 路径，默认 `remote_car.db` |

必填项缺失时服务启动即报 `RuntimeError` 并提示缺失项。`database_config.json` 仅作为备份工具的非敏感配置保留。

### 3. 启动服务

```bash
# 启动主服务（监听 0.0.0.0:5001，debug 模式）
python main.py

# （可选）启动设备端模拟器（监听 0.0.0.0:8080）
cd simulator
python main.py
```

## 🧩 核心模块说明

### 1. `main.py` — 服务入口（RemoteCarServer）

组合 `DeviceDatabase`（数据层）与 `AliMQTT`（云端能力），通过 Flask 对外提供 5 个 HTTP 接口：

| 路由 | 方法 | 功能 |
| :--- | :--- | :--- |
| `/register_device` | POST | 设备注册 / 更新设备名 |
| `/bind_device` | POST | 遥控器 ↔ 小车双向绑定 |
| `/unbind_device` | POST | 解除绑定关系 |
| `/check_devices` | GET / POST | 查询所有未绑定的小车（type=2） |
| `/get_binddev` | GET / POST | 查询设备自身的绑定对端（固件上电调用，响应精简） |

### 2. `app/database.py` — 数据库管理（DeviceDatabase）

- **连接池**：初始化时创建 `pool_size`（默认 10）个 SQLite 连接放入 `Queue`；每个线程通过 `threading.local` 绑定并复用一条连接（`get_conn()` / `release_conn()`）。
- **建表**：`init_database()` 自动创建 `devices` 表及 `idx_device_name`、`idx_product_key`、`idx_type` 三个索引。
- **数据操作**：`add_device`（新增，重复返回 -1）、`update_name`（更新类型与名称）、`bind_device` / `unbind_device`（双向绑定/解绑）、`check_devices`（按类型查询未绑定设备）、`get_devices`（按 MAC 查询，返回阿里云三元组格式）、`get_binddev`（按 MAC 查询绑定对端，LEFT JOIN 自关联，含名称/类型/在线状态）。

#### `devices` 表结构

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `id` | INTEGER | 自增主键 |
| `product_key` | VARCHAR(50) | 产品 Key（三元组之一） |
| `device_name` | VARCHAR(100) | 设备名，约定为设备 MAC 地址（三元组之一），与 `product_key` 联合唯一 |
| `device_secret` | VARCHAR(100) | 设备密钥（三元组之一） |
| `remote` | VARCHAR(50) | 绑定的对端设备 MAC，未绑定为 `NULL` |
| `name` | VARCHAR(100) | 设备显示名称，默认 `DEFAULT` |
| `type` | INTEGER | 设备类型：`1` = 遥控器，`2` = 小车（非法值按 1 处理） |
| `status` | VARCHAR(20) | 设备状态，默认 `active` |
| `is_online` | INTEGER | 在线状态（AMQP 订阅驱动），`0` 离线 / `1` 在线，旧库自动补列 |
| `last_seen_at` | TIMESTAMP | 最近上下线时间，旧库自动补列 |
| `created_at` / `updated_at` | TIMESTAMP | 创建 / 更新时间 |

### 3. `app/aliyun.py` — 阿里云 IoT 客户端（AliMQTT）

- 使用 `access_key` 凭证方式创建 `Iot20180120Client`，接入上海区域端点。
- `register_dev(mac, iot_instance_id, product_key)`：调用 `RegisterDevice` 以 **MAC 地址作为 DeviceName** 在指定产品下注册设备，成功时返回云端下发的三元组数据（`ProductKey` / `DeviceName` / `DeviceSecret`）。

### 4. `app/tools/backup.py` — 备份恢复工具（DatabaseBackup）

独立运行的运维工具（项目根目录执行 `python -m app.tools.backup`）：

| 方法 | 说明 |
| :--- | :--- |
| `backup_database(name)` | 直接复制数据库文件到 `backups/`，默认文件名带时间戳 `backup_YYYYmmdd_HHMMSS.db` |
| `recovery_database(file, confirm)` | 用备份覆盖当前库；覆盖前会自动把当前库备份为 `*.before_recovery`，失败自动回滚；默认交互式确认 |
| `updata_database(name)` | 数据库结构升级：先备份，再为 `devices` 表新增 `name` 列及索引（幂等），完成后把 `back_up` 置 `false` 并写回配置 |

### 5. `simulator/` — 设备端模拟器

模拟小车（ESP32 等）固件中的配网服务，供前端页面与流程联调：

| 路由 | 方法 | 说明 |
| :--- | :--- | :--- |
| `/` | GET | 返回 `root.html` WiFi 配网页面 |
| `/scanap` | GET | 返回模拟的 WiFi 扫描列表（ssid + rssi） |
| `/ota` | GET | 下发模拟固件 `ota.bin` |

`root.html` 配网页面逻辑：扫描/手选 WiFi → 填写密码与小车名（仅允许字母和符号、≤15 位，实时校验）→ `POST /config` 提交 → 轮询 `GET /status` 获取连接状态（`3` 成功 / `6` 密码错误 / `7` 连接中）。注：`/config` 与 `/status` 由真实固件实现，模拟器中未提供，页面会显示等待状态。

### 6. `app/admin/` — 设备管理后台 ✨

基于 Flask Blueprint 实现的 Web 管理后台，挂载在主服务的 `/admin` 路径下，与业务接口共用同一个 `DeviceDatabase` 和 `AliMQTT` 实例。

**页面路由**（需登录，未登录自动跳转登录页）：

| 路由 | 说明 |
| :--- | :--- |
| `/admin/login` · `/admin/logout` | 登录 / 退出 |
| `/admin/` | 设备总览：总数 / 遥控器数 / 小车数 / 已绑定数统计卡片 |
| `/admin/devices` | 设备管理：类型筛选、绑定状态筛选、名称/MAC 搜索、分页；支持改名、解绑、删除、建立绑定、**批量删除/批量解绑**（勾选多台后工具栏操作，跨筛选保留选择） |
| `/admin/devices/<id>` | 设备详情：三元组展示、绑定关系、云端在线状态查询 |

**API 路由**（`/admin/api/*`，会话鉴权，未登录返回 401）：

| 路由 | 方法 | 说明 |
| :--- | :--- | :--- |
| `/admin/api/devices` | GET | 设备列表，参数：`type`(1/2)、`keyword`、`page`、`page_size`(≤100) |
| `/admin/api/devices/<id>` | GET | 设备详情（含三元组） |
| `/admin/api/devices/<id>` | DELETE | 删除设备（解绑对端 + 删本地库 + 尝试删云端） |
| `/admin/api/devices/<id>/rename` | POST | 改名，body: `{"name": "新名称"}`（≤15 字符） |
| `/admin/api/devices/<id>/unbind` | POST | 解除绑定（双向清空） |
| `/admin/api/devices/<id>/cloud_status` | GET | 查询阿里云端在线状态（ONLINE/OFFLINE） |
| `/admin/api/devices/bind` | POST | 按设备 ID 建立绑定，body: `{"remote_id": 1, "car_id": 2}` |
| `/admin/api/devices/batch-delete` | POST | 批量删除，body: `{"ids": [1,2,3]}`（单次 ≤100，本地单事务原子，云端逐台尝试） |
| `/admin/api/devices/batch-unbind` | POST | 批量解绑，body: `{"ids": [1,2,3]}`（单次 ≤100，单事务原子） |
| `/admin/api/statistics` | GET | 设备统计 |

**登录凭证**：默认 `admin / admin123`，可通过环境变量 `ADMIN_USER` / `ADMIN_PASSWORD` 覆盖。使用基于 Cookie 的会话鉴权，API 未登录返回 `401`。

**安全设计**：
- 列表接口不下发 `device_secret`，仅详情页可见；
- 使用 `secrets.compare_digest` 防时序攻击，登录跳转仅允许站内路径（防开放重定向）；
- 删除云端设备失败不阻塞本地删除，返回 `cloud_deleted` 标志供提示。

### 7. `app/r2.py` + OTA — 固件管理与远程升级 ✨

固件存储在 Cloudflare R2（桶 `smartcar`，公开域 `ota.sentaku.trade`，对象键为随机名不泄漏原始文件名）。「固件管理」页上传/删除固件；「设备管理」页对在线设备点 OTA 选择固件下发，阿里云 Pub API 经 MQTT 推送 `code=600` + `data.url`，设备下载升级。

| API | 说明 |
| :--- | :--- |
| `POST /admin/api/firmwares/upload` | 表单 file/version/type(car|joycon)/remark → R2 + 元数据入库 |
| `GET /admin/api/firmwares` / `DELETE /admin/api/firmwares/<id>` | 列表 / 删除（含 R2 对象） |
| `POST /admin/api/ota/send` | `{firmware_id, device_ids}` → Pub 下发 code=600+url（小车 user/joycon，遥控器 user/get） |
| `GET /admin/api/ota/tasks` | 下发记录 |

下发消息：`{"code":600,"url":"https://ota.sentaku.trade/firmware/..."}`（扁平结构，固件直接取 `url` 字段下载升级）

相关配置：`R2_ACCESS_KEY_ID` / `R2_SECRET_ACCESS_KEY` / `R2_BUCKET` / `R2_PUBLIC_URL`；依赖 `boto3`。

## 📡 API 接口文档

> 📄 完整的机器可读接口定义见 [`docs/openapi.yaml`](docs/openapi.yaml)（OpenAPI 3.0，21 个操作，可直接导入 Apifox / Postman / Swagger）。

### 1. 设备注册 `POST /register_device`

设备首次上电调用；若库中已存在该 MAC 则直接更新类型/名称并返回已有三元组。

**请求体：**

```json
{
  "mac": "AABBCCDDEEFF",
  "type": 2,
  "name": "MyCar"
}
```

**响应（成功）：**

```json
{
  "success": true,
  "data": {
    "DeviceName": "AABBCCDDEEFF",
    "DeviceSecret": "xxxx",
    "ProductKey": "xxxx"
  }
}
```

**流程**：查库 → 已存在则 `update_name` 后返回；不存在则调用阿里云 `RegisterDevice` 注册，将三元组写入 `devices` 表后返回。

### 2. 绑定设备 `POST /bind_device`

将遥控器与小车双向绑定（双方 `remote` 字段互指）。要求两台设备均已注册。

**请求体：**

```json
{
  "mac": "遥控器MAC",
  "car": "小车MAC"
}
```

**响应：**

```json
{ "success": true, "car": "小车MAC" }
```

### 3. 解绑设备 `POST /unbind_device`

解除绑定，双方 `remote` 字段均清空。

**请求体：**

```json
{ "mac": "设备MAC" }
```

**响应：**

```json
{ "success": true, "car": "原对端MAC" }
```

### 4. 查询未绑定小车 `GET /check_devices`

返回所有 `type=2` 且 `remote IS NULL` 的设备，供遥控器选择绑定目标（敏感的三元组字段已注释掉，不下发）。

**响应：**

```json
{
  "success": true,
  "device_len": 2,
  "data": [
    { "idx": 1, "mac": "112233445566", "name": "CAR-A" },
    { "idx": 3, "mac": "AABBCCDDEE11", "name": "DEFAULT" }
  ]
}
```

### 5. 查询绑定对端 `GET|POST /get_binddev`

固件上电时调用，查询自身的绑定对端 MAC。响应按固件协议精简设计（设备端 HTTP 缓冲仅 256 字节，不返回名称/在线状态等冗余字段）。

**请求体（POST，复用注册 body 格式；GET 用 `?mac=`）：**

```json
{ "type": 2, "mac": "AABBCCDDEEFF", "name": "MyCar" }
```

**响应（已绑定）：**

```json
{ "success": true, "remote": "112233445566" }
```

**响应（未绑定）：**

```json
{ "success": true }
```

**响应（设备不存在）：**

```json
{ "success": false, "error": "设备不存在" }
```

> 固件拿到 `remote` 即恢复绑定关系，无需重新走绑定流程；`success:false` 时固件会清空本地绑定状态。

## 🔄 核心业务流程

### 设备注册流程

```mermaid
sequenceDiagram
    participant D as 设备(遥控器/小车)
    participant S as 服务端(Flask)
    participant DB as SQLite
    participant A as 阿里云IoT

    D->>S: POST /register_device {mac, type, name}
    S->>DB: get_devices(mac)
    alt 已存在
        S->>DB: update_name(mac, type, name)
        S-->>D: 200 返回已有三元组
    else 新设备
        S->>A: RegisterDevice(mac)
        A-->>S: ProductKey/DeviceName/DeviceSecret
        S->>DB: add_device(三元组, type, name)
        S-->>D: 200 返回新三元组
    end
```

### 绑定/解绑流程

```mermaid
sequenceDiagram
    participant R as 遥控器(type=1)
    participant S as 服务端(Flask)
    participant DB as SQLite

    R->>S: GET /check_devices
    S->>DB: 查询 type=2 且 remote IS NULL
    S-->>R: 可绑定小车列表
    R->>S: POST /bind_device {mac:遥控器, car:小车}
    S->>DB: 校验小车存在后，双方 remote 互指
    S-->>R: 绑定成功
    Note over R,S: 解绑：POST /unbind_device {mac} → 双方 remote 置 NULL
```

### 小车配网流程（Simulator 模拟）

```mermaid
sequenceDiagram
    participant U as 用户手机
    participant SIM as 小车/模拟器(:8080)
    participant S as 服务端(:5001)

    U->>SIM: GET / 打开配网页面
    U->>SIM: GET /scanap 扫描WiFi
    U->>SIM: POST /config {ssid, pswd, name}
    loop 轮询状态
        U->>SIM: GET /status
    end
    SIM-->>U: 状态 3=成功 / 6=密码错误 / 7=连接中
    Note over SIM,S: 配网成功后设备连上网络，<br/>再向服务端发起 /register_device
```

## 🗄 数据库运维

```bash
# 手动执行一次「备份 + 结构升级（幂等）」
python -m app.tools.backup
```

- 备份文件位于 `backups/`，恢复时会先把当前库另存为 `remote_car.db.before_recovery` 以便回滚；
- 升级逻辑通过 `database_config.json` 中的 `back_up` 开关控制，避免重复执行 `ALTER TABLE`。

## ⚠️ 注意事项

1. `.env` 包含阿里云 AccessKey 明文凭证，已被 `.gitignore` 排除，**严禁提交到仓库**；仓库中只提交 `.env.example` 模板。
2. 服务以 `debug=True` 启动，仅适用于开发环境，生产部署请使用 gunicorn / uWSGI 并关闭 debug。
3. 业务接口默认不鉴权；配置 `.env` 的 `API_KEY` 后，设备调用需携带请求头 `X-Api-Key`。
4. 管理后台密码传输采用挑战-响应（PBKDF2 本地派生，明文不出浏览器）；推荐用 `python -m app.auth <密码>` 生成哈希配置到 `ADMIN_PASSWORD_HASH`。
5. 设备上下线状态由 AMQP/STOMP 订阅实时维护（`AMQP_ENABLED` 可关闭）；需在阿里云控制台为消费组订阅「设备状态变化通知」。
6. 管理后台增删改操作均记录审计日志（`admin_logs` 表，后台「操作日志」页可查）。
7. 若曾使用旧版 `config.json`，配置已迁移至 `.env`，旧文件可删除；`database_config.json` 仍被备份工具使用（路径类配置已改为从 `.env` 读取）。

## 🔒 安全与可靠性机制（本轮加固）

| 机制 | 说明 |
| :--- | :--- |
| 密码哈希存储 | `app/auth.py` 提供 PBKDF2-SHA256（10 万次迭代）哈希，`.env` 配 `ADMIN_PASSWORD_HASH`（优先）或明文兼容 |
| 挑战-响应登录 | 登录页先取 `salt+nonce`，前端 WebCrypto 本地派生摘要提交，全程不传明文密码；nonce 一次性、120 秒有效 |
| 业务接口鉴权 | `X-Api-Key` 请求头校验，未配置则开发模式放行 |
| 连接池重构 | `connection()` 上下文管理器：显式事务（`BEGIN IMMEDIATE`）、异常自动回滚、连接必然归还池；WAL 模式 + busy_timeout，并发写排队而非冲突 |
| 在线状态实时化 | `app/amqp.py` STOMP 订阅（端口 61614/TLS）接收 `/as/mqtt/status/` 消息，更新 `is_online`/`last_seen_at`；指数退避重连、messageId 去重；**按事件时间做乱序过滤**——设备断网重连时云端踢旧连接产生的 417 下线消息若晚于新上线到达，会被忽略，避免误标离线 |
| 审计日志 | 登录/改名/绑定/解绑/删除全部入 `admin_logs` 表（操作人/IP/详情），后台可视化查看 |
| 统一日志 | `app/logger.py`：控制台+文件双输出、按大小轮转，全项目 print 已替换 |
| 绑定防覆盖 | `bind_device` 绑定前校验双方未绑定，已绑定则拒绝（不再静默覆盖） |
| 备份工具统一配置 | 数据库路径从 `.env`（settings）读取，与主服务永不不同步 |
