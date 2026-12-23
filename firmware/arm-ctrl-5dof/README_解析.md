# robot_arm_ctrl — 主控板固件（老师版）

> 硬件：STM32F405RGTx
> 框架：FreeRTOS + HAL + CMake
> 位置：`D:\code\GraduationProject\research\teacher\robot_arm_ctrl\`
> 来源：老师提供的 `robot_arm_ctrl.zip`

## 1. 它能干什么

**这是机械臂主控。** 它通过 CAN 控制 6 个关节电机 + 1 个夹爪，做运动学解算（正解/逆解）、轨迹规划，接收上位机命令。

**它不直接驱动任何电机**——只发 CAN 命令，电机驱动由下面的 `stepper_motor_driver` 完成。

## 2. 系统链路

```
上位机（串口/USB）
    ↓  ASCII 命令
主控 robot_arm_ctrl (F405)
    ↓  FreeRTOS 任务调度
DummyRobot::MoveJ() 运动学解算
    ↓  CtrlStepMotor::SetAngle()
CAN 帧（ID=1~6, cmd=0x07 位置+速度）
    ↓
6 块驱动板 stepper_motor_driver (F103)
    ↓  TB67H450 + MT6816 闭环
电机转动
```

## 3. 电机配置（dummy_robot.cpp:64-70）

| 关节 | CAN ID | 反转 | 减速比 | 角度限位 |
|---|---|---|---|---|
| ALL | 0 | 否 | 1 | ±180°（广播） |
| J1 | 1 | 是 | 30 | -170~170° |
| J2 | 2 | 否 | 30 | -73~90° |
| J3 | 3 | 是 | 30 | 35~180° |
| J4 | 4 | 否 | 24 | ±180° |
| J5 | 5 | 是 | 30 | ±120° |
| J6 | 6 | 是 | 50 | ±720° |
| 夹爪 Hand | 7 | — | — | — |

**启动流程（Main()）：**

```
StartUartServer() → StartCanServer(CAN1) → 等 500ms → dummy.Init()
  → DiscoverMotors() 扫描 6 个电机 → 设置模式/速度
  → IMU 初始化 → OLED 初始化 → 创建任务
```

**`dummy.Init()` 会打印：`x/6 motors online, robot READY/DEGRADED`**

## 4. CAN 配置

| 项 | 值 |
|---|---|
| CAN1 | PB8=RX, PB9=TX |
| CAN2 | PB12=RX, PB13=TX |
| **波特率** | **500 kbps**（Prescaler=7, BS1=3TQ, BS2=2TQ） |

**⚠️ 这个波特率和学长版（1 Mbps）不同。主控和驱动板必须一致。**

## 5. 串口命令（怎么让电机转）

**通过 USB CDC 或 UART4 发文本命令（115200）：**

### 系统命令（前缀 `!`）

| 命令 | 作用 |
|---|---|
| `!START` | 使能机械臂 |
| `!STOP` | 急停 |
| `!HOME` | 回零 |
| `!RESET` | 休息姿态 |
| `!CALIBRATION` | 校准零点 |
| `!DISABLE` | 失能 |

### 查询命令（前缀 `#`）

| 命令 | 作用 |
|---|---|
| `#GETJPOS` | 读 6 个关节角 |
| `#GETLPOS` | 读末端位姿 XYZABC |
| `#STATUS` | 读 6 个电机在线状态 |
| `#CMDMODE n` | 设置命令模式（1/2/3） |

### 运动命令（**让电机转**）

| 命令 | 格式 | 例子 |
|---|---|---|
| `>` | `>j1,j2,j3,j4,j5,j6[,speed]` | `>10,0,0,0,0,0` → J1 转到 10° |
| `@` | `@x,y,z,a,b,c[,speed]` | 笛卡尔空间（逆解） |
| `&` | 轨迹模式 | — |

**完整示例（让 J1 转 10 度）：**

```
!START
>10,0,0,0,0,0
#GETJPOS
```

### 命令处理位置

- `User/Protocols/ascii_protocol.cpp` — `OnUsbAsciiCmd`（USB）、`OnUart4AsciiCmd`（UART4）
- `Robot/Instances/dummy_robot.cpp:ParseCommand` — `>`/`@`/`&` 的解析和 MoveJ

## 6. ⚠️ 已知问题（老师的 README 写的）

**CAN 无应答者导致 OLED 黑屏 / 蜂鸣器失灵：**

```
CAN 总线没设备 → bxCAN 自动重传无 ACK → 邮箱锁死
→ 信号量等待卡死 → 软件 I2C 被抢占 → OLED 黑屏
```

**解决：确保总线上至少有一个通电的驱动板，或接 CAN 调试器。**

**具体见 `README.md` 第 3 节和 `debug-comm-task-hang.md`。**

## 7. 已知问题 2

**`commTask` 栈 45000 字节过大 → osThreadNew 卡死。**

**建议改 2048~8192，或增大 configTOTAL_HEAP_SIZE。**

## 8. 目录结构

```
robot_arm_ctrl/
├── Core/           HAL + FreeRTOS + main.c
├── Bsp/
│   ├── Communication/   CAN/UART/USB 协议层
│   ├── Gpio/            PWM/Encoder/RGB/Buzzer
│   ├── Imu/             MPU6050
│   ├── Memory/          模拟 EEPROM
│   └── Utils/           软件 I2C / 时间工具
├── User/           main.cpp + 协议解析
├── Robot/          dummy_robot.cpp（运动学 + 电机控制）
├── 3rdParty/       u8g2 + fibre
└── Drivers/        CMSIS + HAL
```

## 9. 编译

```powershell
$env:PATH="D:\software\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;D:\software\STM32CubeCLT_1.22.0\CMake\bin;D:\software\STM32CubeCLT_1.22.0\Ninja\bin;$env:PATH"
cd "D:\code\GraduationProject\research\teacher\robot_arm_ctrl"
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```
