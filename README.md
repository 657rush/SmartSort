<div align="center">

# SmartSort

**基于视觉识别的机械臂抓取分拣系统（端-边-云闭环）**

*ESP32-S3-CAM · Ascend 310B1 YOLOv8 · OneNET MQTT · STM32F405/F103 CAN 1 Mbps · PyBullet 1:1 仿真*

[![STM32](https://img.shields.io/badge/MCU-STM32F405_%7C_STM32F103-03234B?logo=stmicroelectronics&logoColor=white)](firmware/)
[![CAN Bus](https://img.shields.io/badge/CAN-1_Mbps_%7C_6%2F6_Online-0E8A16)](#硬件配置与-6-轴参数)
[![Edge AI](https://img.shields.io/badge/NPU-Ascend_310B1_%7C_YOLOv8n-FF6F00)](#核心工程亮点)
[![Cloud IoT](https://img.shields.io/badge/Cloud-OneNET_MQTT_%7C_Flask-5319E7)](cloud/onenet_demo/)
[![Simulator](https://img.shields.io/badge/Sim-PyBullet_OpenGL_60fps-006B75)](https://github.com/657rush/SmartSort/releases/tag/sim-v1.0)
[![Issues](https://img.shields.io/github/issues/657rush/SmartSort?label=Roadmap%20Issues)](https://github.com/657rush/SmartSort/issues)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

[系统架构](#系统全景架构) · [工程亮点](#核心工程亮点) · [硬件参数](#硬件配置与-6-轴参数) · [实操手册](#快速上手与安全实操) · [排错避坑](#实机安全红线与排错备忘-war-stories) · [路线图](#研发路线图) · [上游致谢](#上游继承与开源致谢)

</div>

---

## 系统全景架构

```mermaid
flowchart LR
    subgraph Vision["感知端"]
        CAM["ESP32-S3-CAM<br/>(OV3660 · MJPEG / /capture)"]
    end

    subgraph Edge["边缘端（Orange Pi AIpro · Ascend 310B1）"]
        RELAY["视频中继服务<br/>(cam_relay_pusher.py)"]
        NPU["YOLOv8n NPU 推理<br/>(mindx.sdk · 10.6ms)"]
        BRIDGE["OneNET MQTT 桥接<br/>(edge_onenet_bridge.py)"]
    end

    subgraph Cloud["云端与终端"]
        ONENET["中国移动 OneNET<br/>(MQTT 物模型)"]
        WEB["Flask 极简深灰中控台<br/>(PC 一屏 / 手机 H5)"]
    end

    subgraph Arm["执行端（Dummy 1 代复刻）"]
        F405["STM32F405 主控<br/>(SmartSort v1.3.2)"]
        CAN["CAN 1 Mbps 菊花链<br/>(同向线→M1 · 反向线级联)"]
        DRV["6× STM32F103 驱动板<br/>(stabilized motor-driver)"]
        GRIP["J1–J5 姿态 + J6 机械夹爪<br/>(直驱 1:1 · 0°闭合/+角张开)"]
    end

    subgraph DigitalTwin["数字孪生"]
        SIM["PyBullet 1:1 仿真<br/>(原生 OpenGL 60fps)"]
    end

    CAM -->|"/stream · /capture"| RELAY
    CAM -.->|"目标检测期"| NPU
    NPU -.->|"类别/像素坐标"| BRIDGE
    RELAY -->|"HTTP /api/push"| WEB
    WEB <-->|"OpenAPI"| ONENET
    ONENET <-->|"MQTT QoS"| BRIDGE
    BRIDGE <-->|"USART1 115200<br/>热插拔自愈"| F405
    F405 <--> CAN
    CAN <--> DRV
    DRV --> GRIP
    SIM -.->|"同源坐标与姿态验证"| F405
```

> **架构设计原则**：控制信令（OneNET MQTT 物模型）与视频流（HTTP MJPEG 推流）**双通道解耦**，低延迟预览不阻塞关键急停与关节指令；主控与驱动板均保留完整离线串口调试能力，并配齐与真机坐标系一致的 PyBullet 单窗口仿真环境。

---

## 核心工程亮点

| 模块 | 当前状态 | 关键工程化改进 |
|---|---|---|
| **主控固件（6 轴原版）** [`firmware/arm-ctrl/`](firmware/arm-ctrl/) | `v1.3.2` (`0ac93ea`) 稳定保留 | 修复 TX 令牌泄漏、启用 `AutoBusOff`/`AutoRetransmission`、位时序重构为 `14 TQ (78.6%)`、消除 CAN RX ISR 阻塞打印；栈局部组帧与按轴版本计数；`MoveL` 弧度转换与 FK 可达性校验（`≤ 2.0 mm`）；`Respond()` 与 `UART_TX_BUFFER_SIZE` 扩至 `256 B` 并实时刷新 `#STATUS`；实测 **~4000 帧 CAN 0 错误**。 |
| **主控固件（5 轴 + 夹爪）** [`firmware/arm-ctrl-5dof/`](firmware/arm-ctrl-5dof/) | `4550cc2` **已烧录实测通过** | 面向 **J1–J5 控姿态 + J6 控机械夹爪** 解耦改造：`User/gripper_config.h` 内置 **7 点实测 LUT**（`0°=闭合抵住 0mm`、`+4160°=全开 ~121.6mm`、`L_grip=80mm`）；`MoveJ`/`MoveL`/`!HOME`/`!RESET` 冻结 J6；`SetCurrentLimitTransient()` 仅写 RAM 保护 Flash；实机验收空夹 `GRIP_EMPTY`、硬物 `21.9mm` 力控停夹及 `@250,0,0` 指尖余量 `~3mm`。 |
| **驱动板固件** [`firmware/motor-driver/`](firmware/motor-driver/) | `edd6666` **6/6 板已刷** | 链接脚本锁死 `FLASH LENGTH = 95K`，硬保护 `0x08017C00` MT6816 校准表与 `0x0801FC00` EEPROM；启用 `AutoBusOff`/`AutoRetransmission` 与硬件双 16-bit 过滤器；`BASEPRI` 短临界区非阻塞入箱（零干扰 20 kHz `TIM4` 闭环）；移除 ISR 阻塞与 `Error_Handler()`；补回老师版遗漏的 `motionPlanner.AttachConfig()`（根治 LED1 双闪不到位）；**当场验证 `M1↔M2` 排线重插不断电热恢复 `6/6 ONLINE`**。 |
| **云端与边缘** [`cloud/onenet_demo/`](cloud/onenet_demo/) | `eb2f93d..fe447de` 已上线 | 极简深灰工业中控台（PC 一屏 `100vh` / 手机 H5 自适应），4:3 无黑边实时画面 + 左上角单处 `FPS/延迟/KB` HUD；支持 `J1–J6` 选轴、逆解坐标 `@x,y,z,a,b,c` 与 `#GETLPOS`、防翻腕姿态预设与安全设零点；边缘端 `nmcli` 永久根治 `usb0` 抢路由、`systemd` 双自启、修复 Python 3.9 `termios.error` 串口热插拔自愈。 |
| **1:1 仿真** [`sim/`](sim/) | [`sim-v1.0` Release](https://github.com/657rush/SmartSort/releases/tag/sim-v1.0) | 基于木子晓汶一代 CAD 网格构建，原生 OpenGL `SetParent` 嵌入真单窗口 **60 fps** 渲染；内置 10 Hz 虚拟俯拍摄像头（位姿可拖拽与持久化）；提供 Windows 免安装便携包（解压即用），自动适配中文路径缓存。 |

---

## 硬件配置与 6 轴参数

### 关节参数表（以主控源码实测为准）

| 关节 | 功能定位 | 减速比 | 方向 `inverse` | 备注 |
|---|---|---|---|---|
| **J1** | 底座旋转 | `50` | `true` | 姿态控制 |
| **J2** | 大臂俯仰 | `50` | `true` | 姿态控制（折叠态 `-73°`） |
| **J3** | 小臂俯仰 | `50` | `false` | 姿态控制（L 形 `90°` / 折叠 `180°`） |
| **J4** | 腕部旋转 | `50` | `true` | 姿态控制 |
| **J5** | 腕部俯仰 | `50` | `true` | 姿态控制 |
| **J6** | **末端机械夹爪** | **`1`**（直驱） | `true` | **`0°` = 闭合抵住（`0mm`），正角张开 `0~4160°`（`~121.6mm`）** |

### 安全基准位姿

| 位姿 | 指令 / 欧拉角 | 用途 |
|---|---|---|
| 折叠休眠态 `REST_POSE` | `(0, -73, 180, 0, 0, 0)`（`!RESET`） | **上下电与 `#APPLY_HOME 0` 唯一推荐基准姿** |
| L 形零位 `L-Pose` | `(0, 0, 90, 0, 0, 0)`（`!HOME`） | 工作起始与水平朝前基准姿 |
| 垂直朝下（安全预设） | `A=180, B=0, C=180` | **务必用 `C=180` 避开 `C=0` 翻腕边界** |
| 水平朝前（安全预设） | `A=0, B=90, C=0` | 水平伸展调试基准 |

- **CAN 节点拨码规则**：`nodeID = !ID0 | (!ID1 << 1) | (!ID2 << 2)`（PA8/PA9/PA10，1 Mbps 菊花链）。

---

## 仓库结构与文档索引

```text
SmartSort/
├── .github/ISSUE_TEMPLATE/      # 故障报告与工程任务中文模板
├── firmware/
│   ├── arm-ctrl/                # STM32F405 主控固件（6 轴完整原版，v1.3.2）
│   ├── arm-ctrl-5dof/           # STM32F405 主控固件（5 轴姿态 + J6 机械夹爪解耦版）
│   └── motor-driver/            # STM32F103 驱动板稳定版固件（6/6 通用，95KB Flash 保护）
├── cloud/
│   ├── onenet_demo/             # OneNET 网页中控台、MQTT 边缘桥接、纯转发推流与物模型
│   └── video_demo/              # 早期公网 MJPEG 直播接收端
├── vision/
│   └── esp32-s3-cam/            # ESP32-S3-CAM 图像采集固件（WiFi 配网 + /capture + MJPEG）
├── sim/                         # PyBullet 1:1 仿真环境（含 29 个轻量化 STL 网格）
└── docs/                        # 架构设计文档与主控串口命令手册
```

### 核心文档直达

- [系统功能与架构设计文档](docs/系统功能与架构设计文档.md) — 端-边-云总体设计、Topic/API/表结构规范
- [5 轴 + J6 夹爪固件说明 (`arm-ctrl-5dof`)](firmware/arm-ctrl-5dof/README_5DOF.md) — 4 项占位参数替换、解耦差异与夹爪指令
- [主控串口命令手册（v1.3.2）](docs/主控串口命令手册.md) — 全量 USART1 指令、标定流程与 `#CAN_STAT` 诊断
- [OneNET 配置与物模型指南](cloud/onenet_demo/OneNET配置与物模型指南.md) — 平台配置、物模型导入与部署说明
- [ESP32-S3-CAM 采集固件说明](vision/esp32-s3-cam/README.md) — 配网、`/stream` 与 `/capture` 接口说明
- [驱动板源码解析](firmware/motor-driver/README_解析.md) · [主控源码解析](firmware/arm-ctrl/README_解析.md)

---

## 快速上手与安全实操

<details>
<summary><b>1. 主控 & 驱动板编译与烧录（⚠️ 驱动板严禁使用 <code>-e all</code>）</b></summary>

```powershell
# 配置 STM32CubeCLT 工具链（Windows PowerShell）
$env:PATH="D:\software\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;D:\software\STM32CubeCLT_1.22.0\CMake\bin;D:\software\STM32CubeCLT_1.22.0\Ninja\bin;$env:PATH"
$CLI="D:\software\STM32CubeCLT_1.22.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"

# 编译主控（STM32F405）
cd firmware\arm-ctrl
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release; cmake --build build
& $CLI -c port=SWD mode=normal -w build\robot_arm_ctrl.hex -v -rst

# 编译驱动板（STM32F103，4×42 与 2×35 共用同一份 HEX）
cd ..\motor-driver
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release; cmake --build build

# 【强烈建议】首次烧录单块驱动板前，先整片备份 128 KB（保护 MT6816 校准表与 EEPROM）
& $CLI -c port=SWD mode=normal -u 0x08000000 0x20000 backup_nodeX_full128k.bin

# 安全烧录（绝不要加 -e all！仅擦写固件所在扇区，不碰 0x08017C00 与 0x0801FC00）
& $CLI -c port=SWD mode=normal -w build\stepper_motor_driver.hex -v -rst
```

</details>

<details>
<summary><b>2. 折叠态安全零位标定四步法 & 常用 USART1 命令</b></summary>

1. **断电手动摆姿**：手动将机械臂摆至折叠休眠态 `REST_POSE (0, -73, 180, 0, 0, 0)`。
2. **上电（暂不 `!START`）**：接通 24V 电源，保持电机断力自由态。
3. **写入零点**：串口（`115200`，须勾选自动 `\r\n`）发送 `#APPLY_HOME 0`，确认返回 `ok APPLY_HOME ALL (.../6 online) saved`。
4. **重启生效**：发送 `#REBOOT`（或手动断电重启一次），零点清零生效。

| 命令 | 说明 |
|---|---|
| `#APPLY_HOME <0\|1..6>` | 将当前机械位置写入驱动板零点并存 Flash（`0` 广播在线轴，使能/失能态均可用） |
| `#REBOOT` | 广播重启驱动板并复位主控芯片 |
| `#CAN_STAT` | 查询 CAN1 收发/错误/超时/Bus-Off 计数与硬件 `TEC/REC` |
| `#STATUS` / `#GETJPOS_LIVE <n>` | 实时刷新在线状态 / 同步读取指定节点当前角度 |
| `!START` / `!STOP` | 使能电机 / 急停断力 |
| `!HOME` / `!RESET` | 慢速安全移至 L 形零位 / 折叠休眠态（随时可 `!STOP`） |

</details>

<details>
<summary><b>3. OneNET 云端中控台 & 香橙派边缘桥接部署</b></summary>

```bash
# 服务端启动（需先复制 .env.example 为 .env 并填入自己的 OneNET 凭证）
cd cloud/onenet_demo
cp .env.example .env
pip install -r requirements.txt
python server.py

# 边缘端串口桥接（连接 STM32F405 USART1）
python edge_onenet_bridge.py --serial /dev/ttyUSB0 --baud 115200

# 边缘端轻量视频中继（纯标准库转发 MJPEG，无 YOLO 依赖）
python cam_relay_pusher.py
```

> 真实凭证、域名与服务 IP 均通过 `.env` 注入（已被 `.gitignore` 忽略），完整 OneNET 平台配置与物模型导入步骤见 [OneNET配置与物模型指南.md](cloud/onenet_demo/OneNET配置与物模型指南.md)。

</details>

<details>
<summary><b>4. PyBullet 1:1 仿真运行 & Windows 免安装便携版</b></summary>

- **免安装体验**：前往 [Releases `sim-v1.0`](https://github.com/657rush/SmartSort/releases/tag/sim-v1.0) 下载 `MuziSim_Portable_Win64.zip`（约 48.5 MB），解压双击 `MuziSim.exe` 即可运行。
- **源码运行**（需 Python 3.10 + `pybullet` + `numpy` + `pillow` + `trimesh`）：
  ```powershell
  python sim\run_sim.py              # 交互式原生 OpenGL 60fps 单窗口界面
  python sim\run_sim.py --headless   # 无头验收并生成 preview_muzi_v1.png
  ```

</details>

---

## 实机安全红线与排错备忘 (War Stories)

| # | 踩坑现象 | 根因说明 | 工程规程 / 修复方案 |
|---|---|---|---|
| 1 | 关机再开机后零位跑偏 | MT6816 为单圈磁编码器，搭配 `1:50` 减速器后上电绝对窗口仅 **`±3.6°`** | 每次上下电必须保持折叠态 **`REST_POSE`** |
| 2 | 拆装夹爪后首次绝对指令狂转多圈 | 驱动板 20 kHz 闭环在 `MODE_STOP` 下仍持续累加 `realPosition` | **拆装机械件务必断电**；操作前先 `#REBOOT`/`#APPLY_HOME` 并查 `#GETJPOS_LIVE` |
| 3 | 逆解垂直朝下指令猛甩扯线 | `@x,y,z,180,0,0` 正踩 `J4` `0°/±180°` 翻腕边界，`MoveL` 切解剧烈甩腕 | 垂直朝下**必须使用 `A=180, B=0, C=180`**（网页已设默认值） |
| 4 | 整串离线但 `#CAN_STAT` 0 错误 | 菊花链排线插松（如 `M1↔M2`），`M1` 仍在线代回 ACK | **仅「主控→M1 `P1`」为 6Pin 同向线，其余板间级联全为反向线** |
| 5 | 重刷驱动板怕丢校准/误触发堵转 | 校准表位于 `0x08017C00`；旧 50 B EEPROM 尾字节易残留非零标志 | 链接脚本锁死 **`95K`**、严禁 `-e all`；刷前整片 128 KB 备份 |
| 6 | 拔插 USB 串口后永久报 `Errno 5` | Python 3.9 下 `termios.error` 不继承 `OSError`/`SerialException` | 发包前校验设备路径存在性 + `except Exception` 释放句柄自动重扫重连 |

---

## 研发路线图

> 进度与任务拆解同步维护在 [GitHub Issues](https://github.com/657rush/SmartSort/issues) 与 Milestones 中：

### `v1.x` 端-边-云基础链路与硬件稳定化（已完成）
- [x] [#1](https://github.com/657rush/SmartSort/issues/1) **CAN 总线偶发掉线根治**：主控 `v1.3.2` + 6/6 驱动板稳定化重构与不断电热恢复验证
- [x] [#2](https://github.com/657rush/SmartSort/issues/2) **OneNET 端-边-云远程示教台**：极简深灰中控台、`systemd` 开机自启与串口热插拔重连

### `v2.0` 自动分拣与视觉复检闭环（进行中）
- [x] [#3](https://github.com/657rush/SmartSort/issues/3) **J6 机械夹爪四项行程标定与云端/OneNET 限位放开**（`0°=闭合 / +4160°=全开`、`L_grip=80mm`）
- [x] [#4](https://github.com/657rush/SmartSort/issues/4) **主控 `MoveL` 改造为 5 轴解耦逆解（含夹爪偏置）与 J6 电流环力反馈防损夹持**（已实机验收）
- [ ] [#5](https://github.com/657rush/SmartSort/issues/5) 锁定 3~4 类真实电子模块实物，自采训练 YOLOv8n 并部署昇腾 NPU (`.om`)
- [ ] [#6](https://github.com/657rush/SmartSort/issues/6) 单目 9 点手眼标定与搬运后 4 格 ROI 视觉复检闭环状态机

### `v2.5` 数据持久化与百次实测看板（规划中）
- [ ] [#7](https://github.com/657rush/SmartSort/issues/7) 云端 SQLite 分拣记录持久化、复检快照归档与百次实测统计看板
- [ ] [#8](https://github.com/657rush/SmartSort/issues/8) 进阶优化：对齐主控与驱动板 CAN 位时序采样点并补充长时压测

---

## 上游继承与开源致谢

本项目的机械臂主控与闭环步进驱动板底座站在优秀的开源生态之上，特此明确溯源并致谢：

- **木子晓汶 Dummy 一代开源仓库**（[`switchpi/dummy`](https://gitee.com/switchpi/dummy)）：本项目 **`firmware/arm-ctrl/`（STM32F405 主控）** 与 **`firmware/motor-driver/`（STM32F103 42/35 闭环驱动板）** 的核心源码与硬件方案均继承自木子晓汶 Dummy 一代复刻工程（`sim/` 仿真模型亦基于同系 CAD 网格构建）。本项目在此基础上完成了 CAN 总线稳定性重构、Flash 校准保护区锁定、老师版 `AttachConfig` 遗漏 Bug 修复、USART1 诊断/实时刷新扩展、`MoveL` FK 校验与 J6 夹爪/云边端体系集成。
- **稚晖君 Dummy-Robot 开源项目**（[`peng-zhihui/Dummy-Robot`](https://github.com/peng-zhihui/Dummy-Robot)）：提供原始 6 轴桌面级机械臂运动学框架、Ctrl-Step 闭环步进协议与整体硬件架构思想。
- **相关开源组件与生态**：`Ultralytics YOLOv8`、`Ascend CANN / mxVision (mindx.sdk)`、`PyBullet`、`Flask`、`paho-mqtt`、`u8g2`、`Fibre`、`ESP32-Camera`。

---

## 开源许可证

由于本项目主控与驱动板固件源码继承自采用 **GNU GPL-3.0** 协议的 [`switchpi/dummy`](https://gitee.com/switchpi/dummy)，本仓库遵循上游协议要求，整体采用 **[GNU General Public License v3.0 (GPL-3.0)](LICENSE)** 开源。二次修改与分发时请保留上游版权声明、标明修改记录并以相同协议开源。
