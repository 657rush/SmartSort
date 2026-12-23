# stepper_motor_driver — 电机驱动板固件（老师版）

> 硬件：STM32F103CBTx
> 位置：`D:\code\GraduationProject\research\teacher\stepper_motor_driver\`
> 来源：老师提供的 `stepper_motor_driver.zip`

## 1. 它能干什么

**这是单个电机的闭环驱动固件。** 每块驱动板驱动一个步进电机，用 MT6816 磁编码器做闭环，FOC + TB67H450 双 H 桥。

**它接收两种命令：**

| 接口 | 用途 |
|---|---|
| **UART**（PB6=TX, PB7=RX, 115200） | 控制**本机**电机 |
| **CAN**（500 kbps） | 控制 CAN 网络上的电机节点 |

## 2. 硬件链路

```
主控 CAN 命令 / 串口命令
    ↓
CtrlStepMotor 协议解析（interface_can.cpp / interface_uart.cpp）
    ↓
Motor 状态机（位置/速度/电流环）
    ↓  FOC (DCE 控制)
TB67H450 双 H 桥 → 电机相电流
    ↓
MT6816 磁编码器（SPI）→ 闭环反馈
```

## 3. ⚠️ 串口引脚（和老师学长版不同）

| 版本 | USART1 TX/RX |
|---|---|
| **老师版** | **PB6 / PB7** |
| 学长版（switchpi/dummy） | PA9 / PA10 |

**⚠️ PB6/PB7 在老师驱动板上是串口，不是 I2C。驱动板没有 IMU。**

## 4. 串口命令（本机电机）

**格式：`<命令><数值>`，115200 8N1**

| 命令 | 功能 | 示例 |
|---|---|---|
| `c1.5` | 电流环 1.5 A | `c 1.5` |
| `v10.0` | 速度环 10 圈/秒 | `v 10.0` |
| `p3.5` | 位置环 3.5 圈 | `p 3.5` |
| `h` | 当前位置设为零点 | `h` |
| `kp 500` | 设置 DCE Kp | `kp 500` |
| `o` | 查询零点偏移 | `o` |
| `@ ...` | CAN 桥接命令 | `@ 1 POS 3.5` |

**让单个电机转的最快方法：**

```
1. 编码器校准（必须）：同时按住两个按键上电 2-3 秒
2. 串口发：v1.0    → 以 1 圈/秒转
           v0      → 停
           p3.14   → 转到 3.14 圈
```

## 5. CAN 协议

**CAN ID 格式（11 位标准帧）：**

```
高 4 位 = 目标节点 ID（0 = 广播）
低 7 位 = 命令码
```

**命令码：**

| 码 | 功能 | 数据 |
|---|---|---|
| 0x01 | 使能 | uint32 (1/0) |
| 0x02 | 触发校准 | 无 |
| 0x03 | 电流环 | float A |
| 0x04 | 速度环 | float rps |
| **0x05** | **位置环** | float 圈 + uint8 响应标志 |
| 0x06 | 位置+时间 | float + float |
| 0x07 | 位置+限速 | float + float |
| 0x11~0x1B | EEPROM 配置 | 4字节值 + 1字节保存标志 |
| 0x21~0x24 | 查询电流/速度/位置/零点 | — |
| 0x7E/0x7F | 恢复出厂/重启 | — |

**数据编码：小端序（Little-Endian）**

## 6. CAN 桥接（串口控制其他节点）

**格式：`@ <节点ID> <命令缩写> [参数]`**

```
@ 1 EN 1          使能节点1
@ 2 POS 3.5       节点2转3.5圈
@ 1 VEL 10.0      节点1以10圈/秒转
@ 2 GCUR          查询节点2电流
```

**命令缩写：EN CAL CUR VEL POS POST POSV | NID CLIM VLIM ACC HOME AUTOEN KP KV KI KD STALL | GCUR GVEL GPOS GOFF | ERASE REBOOT**

## 7. 关键模块

```
Ctrl/
├── Motor/       motor.cpp（28.6KB，FOC 核心）
├── Driver/      tb67h450_base.cpp（H桥驱动）
├── Encoder/     mt6816_base.cpp（磁编码器）
├── Calibrator/  encoder_calibrator_base.cpp（编码器校准）
├── Tracker/     current/velocity/position/trajectory tracker
└── Signal/      button / led
Port/            硬件适配层（STM32 具体实现）
User/Protocols/  CAN/UART 协议
```

## 8. 编译

```powershell
$env:PATH="D:\software\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;D:\software\STM32CubeCLT_1.22.0\CMake\bin;D:\software\STM32CubeCLT_1.22.0\Ninja\bin;$env:PATH"
cd "D:\code\GraduationProject\research\teacher\stepper_motor_driver"
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## 9. 注意：CAN 波特率必须匹配

**老师版驱动板是 500 kbps。**

**如果驱动板烧的是学长固件（1 Mbps），而主控烧老师固件（500 kbps），CAN 通信会失败。**

**你说现在能通信了——说明两边波特率一致（可能驱动板也是老师版，或主控也是 1 Mbps）。** 验证方法：主控发 `#STATUS`，看几家电机 ONLINE。
