# 中国移动 OneNET 平台配置与物模型指南（SmartSort 机械臂控制 Demo）

本方案采用 **控制走 OneNET（物模型 MQTT / OpenAPI） + 视频流直推云服务器（MJPEG `:8084`）** 的双通道架构：
- 浏览器网页无需直连实验室局域网，点击按钮调用本 Demo 后端 → OneNET `set-device-property` OpenAPI → OneNET MQTT Broker 下发给 `arm01` → 边缘脚本执行并回写 STM32 串口指令；
- 画面流继续走你的阿里云服务器 `:8084/stream`，不占用 OneNET 流量和物模型额度。

---

## 一、在 OneNET 控制台创建产品

1. 登录 **中国移动物联网开放平台（OneNET）** 控制台 → **产品开发** → **创建产品**。
2. 按以下参数填写：
   - **产品品类**：`自定义品类`（或工业/机器人相关品类）
   - **产品名称**：`SmartSort-Arm`（可自定义）
   - **节点类型**：`直连设备`
   - **接入协议**：`MQTT`
   - **数据协议**：`OneJson`（**关键**：必须选 OneJson 才能使用物模型与 `$sys/{pid}/{device}/thing/property/*` 主题）
   - **联网方式**：`Wi-Fi`（或以太网，不影响协议）
   - **鉴权方式**：`密钥`（Token）
3. 创建完成后，记下 **产品 ID（`ONENET_PRODUCT_ID`）**。

---

## 二、配置物模型（属性列表）

进入刚才创建的产品 → **物模型设置** → **自定义功能** → 依次添加以下 **属性（Property）**。

> 标识符必须与代码 **完全一致（区分大小写）**，否则网页下发的属性会被平台拒绝。

### 1. 下行控制属性（网页 → OneNET → 机械臂，读写类型选「读写」）

| 功能名称 | 标识符 | 数据类型 | 读写 | 取值范围 / 说明 |
|---|---|---|---|---|
| 机械臂使能 | `arm_enable` | `bool`（布尔） | 读写 | `false` 失能/制动，`true` 使能 |
| 机械臂指令 | `arm_cmd` | `string`（字符串） | 读写 | 长度 ≤ 64，如 `!START` / `!STOP` / `!HOME` / `!RESET` / `#STATUS` / `#SET_ANGLE 5 10` |
| 工作模式 | `work_mode` | `string`（字符串） | 读写 | 建议用字符串（兼容性最稳）：`idle` / `classify` / `bom` |
| 单轴目标 | `joint_target` | `string`（字符串） | 读写 | 格式 `节点:角度`，如 `5:10.0` |

### 2. 上行状态属性（机械臂 → OneNET → 网页，读写类型选「只读」）

| 功能名称 | 标识符 | 数据类型 | 读写 | 取值范围 / 说明 |
|---|---|---|---|---|
| 状态机 | `fsm_state` | `string`（字符串） | 只读 | `IDLE` / `ENABLED` / `RUNNING` / `HOME` / `REST` / `EMERGENCY_STOP` |
| J1 关节角 | `j1` | `float`（单精度浮点） | 只读 | `-180.0` ~ `180.0`，步长 `0.1`，单位 `°` |
| J2 关节角 | `j2` | `float`（单精度浮点） | 只读 | `-180.0` ~ `180.0`，步长 `0.1`，单位 `°` |
| J3 关节角 | `j3` | `float`（单精度浮点） | 只读 | `-180.0` ~ `180.0`，步长 `0.1`，单位 `°` |
| J4 关节角 | `j4` | `float`（单精度浮点） | 只读 | `-180.0` ~ `180.0`，步长 `0.1`，单位 `°` |
| J5 关节角 | `j5` | `float`（单精度浮点） | 只读 | `-180.0` ~ `180.0`，步长 `0.1`，单位 `°` |
| J6 关节角 | `j6` | `float`（单精度浮点） | 只读 | `-180.0` ~ `180.0`，步长 `0.1`，单位 `°` |
| 在线节点 | `nodes_online` | `string`（字符串） | 只读 | 例：`1,2,3,4,5,6` |
| 最新回包 | `last_reply` | `string`（字符串） | 只读 | 长度 ≤ 128，如 `ok !START` |

3. 全部添加完毕后，**务必点击页面底部的「保存并发布」**，未发布的物模型不会生效。

---

## 三、创建设备并获取 4 个凭证

1. 左侧菜单 → **设备管理** → **添加设备** → 选择产品 `SmartSort-Arm`。
2. **设备名称** 填：`arm01`（记为 `ONENET_DEVICE_NAME`）。
3. 进入设备详情页，复制 **设备密钥（`sec_key`）** → 填到 `ONENET_DEVICE_KEY`（供边缘脚本 `edge_onenet_bridge.py` 连接 MQTT 使用）。
4. 获取 **OpenAPI 用户级凭证**（供网页后端 `server.py` 调用 OneNET API 使用）：
   - 控制台右上角头像 → **访问权限 / 个人中心**（或 API 调试页面）。
   - 复制 **用户 ID（`ONENET_USER_ID`）** 与 **用户级 AccessKey（`ONENET_ACCESS_KEY`）**。

> 注意：`.env` 中不要把真实密钥提交到 Git 仓库！

---

## 四、MQTT 通信主题与鉴权速查（代码已封装）

边缘设备连接 `mqtts.heclouds.com:1883`：
- **Client ID**：`arm01`（与设备名称一致）
- **Username**：`{ONENET_PRODUCT_ID}`
- **Password**：由 `version=2018-10-31`、`res=products/{pid}/devices/{device_name}` 与 `ONENET_DEVICE_KEY` 计算的 HMAC-SHA1 Token
- **订阅下行控制**：`$sys/{pid}/arm01/thing/property/set`
- **发布控制回执**：`$sys/{pid}/arm01/thing/property/set_reply`
- **发布属性上报**：`$sys/{pid}/arm01/thing/property/post`

网页后端调用 OneNET OpenAPI（`https://iot-api.heclouds.com`）：
- **查询属性**：`GET /thingmodel/query-device-property?product_id=...&device_name=arm01`
- **下发控制**：`POST /thingmodel/set-device-property`
  ```json
  {
    "product_id": "YOUR_PRODUCT_ID",
    "device_name": "arm01",
    "params": {
      "arm_cmd": "#SET_ANGLE 5 10.0",
      "joint_target": "5:10.0"
    }
  }
  ```

---

## 五、运行与联调步骤

### 1. 先在本地跑通 Mock 网页 Demo（无需填 OneNET 密钥）
```powershell
cd D:\code\GraduationProject\SmartSort\cloud\onenet_demo
pip install -r requirements.txt
python server.py
# 浏览器打开 http://127.0.0.1:8085
```
如需同时显示阿里云服务器上的实时推流画面，复制 `.env.example` 为 `.env`，把 `VIDEO_STREAM_URL` 改为 `http://YOUR_SERVER_IP:8084/stream`。

### 2. 填好凭证，切到真实 OneNET 闭环
1. 在 `.env` 中填入 `ONENET_USER_ID`、`ONENET_ACCESS_KEY`、`ONENET_PRODUCT_ID`、`ONENET_DEVICE_NAME=arm01`、`ONENET_DEVICE_KEY`。
2. 终端 A 启动模拟边缘设备连 OneNET（或接上香橙派真串口 `--serial /dev/ttyUSB0`）：
   ```bash
   python edge_onenet_bridge.py --mock
   ```
3. 终端 B 启动网页控制 Demo（自动识别凭证进入 `real` 模式）：
   ```bash
   python server.py
   ```
4. 网页点击「使能电机」「紧急停止」「单轴角度下发」，即可在 OneNET 控制台和终端 A 日志里看到实时双向通信。

### 3. 接真机机械臂注意事项
- 主控 STM32F405 上位机串口默认 `115200 bps`、行尾 `\r\n`。
- 单轴运动前必须先点 **使能电机 (`!START`)**。
- 开关机前确保机械臂处于折叠休眠态 `REST_POSE (0, -73, 180, 0, 0, 0)`，避免 MT6816 单圈编码器上电窗口越界。
