# Robot Arm Ctrl — 机械臂主控固件

> 硬件平台：STM32F405RGTx
> 软件框架：FreeRTOS + HAL 库 + CMake
> 主外设：CAN×2、UART×n、I²C×n（含软件 I²C）、PWM、Encoder、Buzzer、OLED、MPU6050

---

## 1. 工程结构

```
robot_arm_ctrl/
├── Core/                # STM32 HAL 工程入口、FreeRTOS 配置、中间件
│   ├── Inc/             # can.h / usart.h / i2c.h / ...
│   └── Src/             # can.c / freertos.c / main.c / retarget.c
├── Bsp/                 # 板级支持包
│   ├── Communication/   # CAN / UART / USB 协议收发层
│   ├── Gpio/            # Buzzer / RGB / PWM / Encoder
│   ├── Imu/             # MPU6050 驱动 + 滤波器
│   ├── Memory/          # 模拟 EEPROM
│   └── Utils/           # 时间工具 / Arm_math / 软件 I²C
├── User/                # 业务逻辑（main.cpp / can_protocol 等）
├── 3rdParty/            # u8g2 / fibre（协议层）
└── Drivers/             # CMSIS + STM32F4xx HAL
```

启动入口：`User/main.cpp` 中的 `void Main(void)`。在 `Core/Src/main.c` 的 `main()` 里，`main` 调用 `MX_FREERTOS_Init()` 启动 FreeRTOS 调度器，调度器在 `freertos.c` 的 `defaultTask` 入口里调用 `Main()`（`main` 改名而来）。

---

## 2. CAN 总线子系统

### 2.1 硬件配置

- **CAN1**：PB8 (RX) / PB9 (TX) — 板载连接到收发器
- **CAN2**：PB12 (RX) / PB13 (TX) — 板载连接到收发器
- **波特率**：500 kbps（Prescaler=7，BS1=3TQ，BS2=2TQ），见 `Core/Src/can.c`
- **模式**：正常模式 + 自动重传（bxCAN 默认 NART=0）

### 2.2 关键源文件

| 文件 | 角色 |
| --- | --- |
| `Bsp/Communication/interface_can.cpp` | CAN 协议收发、回调注册、邮箱管理 |
| `Bsp/Communication/interface_can.hpp` | `CAN_TxMailbox` / `CAN_context` 数据结构定义 |
| `Bsp/Communication/communication.cpp` | 总线任务入口（`CommunicationTask`） |
| `Core/Src/freertos.c` | `sem_can1_tx` / `sem_can2_tx` 信号量声明与初始化 |
| `User/main.cpp` | 应用层入口（当前在用 `ThreadCanTest` 做冒烟测试） |

### 2.3 发送同步机制

发送采用 **信号量 + 邮箱完成中断** 的标准同步方式：

```
ThreadCanTest                    HAL/bxCAN                       中断
  │                                │                              │
  ├─ CanSendMessage(ctx,...)       │                              │
  │  ├─ osSemaphoreAcquire         │                              │
  │  │   (sem_can1_tx, Forever)    │                              │
  │  │                             │                              │
  │  ├─ HAL_CAN_AddTxMessage ─────▶│ 装入空闲邮箱 0/1/2           │
  │  │                             │ 启动发送                      │
  │  │                             │─────────────────────────────▶│
  │  │                             │  总线位流发送 + 等待 ACK      │
  │  │                             │  ←───────── ACK 应答 ───────│
  │  │                             │ 标记邮箱完成                  │
  │  │                             │─────────────────────────────▶│
  │  │                             │  TxMailbox0/1/2Complete       │
  │  │                             │  → tx_complete_callback()    │
  │  │                             │  → osSemaphoreRelease        │
  │  ◀───── 返回 ──────────────────┤                              │
  │  (sem_can1_tx)                 │                              │
  │                                │                              │
```

`tx_complete_callback` 的实现见 `Bsp/Communication/interface_can.cpp:146`：

```cpp
void tx_complete_callback(CAN_HandleTypeDef* hcan, uint8_t mailbox_idx)
{
    if (hcan->Instance == CAN1)
        osSemaphoreRelease(sem_can1_tx);
    else if (hcan->Instance == CAN2)
        osSemaphoreRelease(sem_can2_tx);
}
```

---

## 3. 已知问题：CAN 测试任务卡死导致 OLED / 蜂鸣器"假性失灵"

> **症状**：`Main()` 中启动 `StartCanServer(CAN1)` 后，**OLED 不显示、蜂鸣器不响**；
> 接上 CAN 调试器**侦听后**立即恢复；**关闭**调试器后又复发。
>
> **状态**：根因已定位；当前 `User/main.cpp` 中的 `ThreadCanTest` 已绕过信号量路径
> （直接用 `HAL_CAN_AddTxMessage`），**临时**规避了 `osWaitForever` 死锁。
> 建议在后续重构中彻底修复。

### 3.1 现象复现

1. 烧录当前固件（`StartCanServer(CAN1)` 在 `Main()` 中被调用）
2. 主控板上电
3. 串口日志：
   ```
   [Main] StartCanServer(CAN1) succeeded.
   [Main] CanTestTask created.
   [Main] All tasks created. Main() exit.
   ```
   — **没有任何 `[CanTest]` 行**
4. OLED 屏幕**空白** / 蜂鸣器**不响**
5. 接入 CAN 调试器并启动"侦听"：OLED 立即开始刷新，蜂鸣器工作正常
6. 关闭调试器：又卡住

> ⚠️ **注意**：在 `ThreadCanTest` 已经改为绕过 `CanSendMessage` 后，
> 串口会出现每秒一行的 `[CanTest] #N: ID=0x030 status=0|1 data=...`。
> `status=0` 表示发送成功进入邮箱；`status=1`（`HAL_ERROR`）表示 3 个邮箱都已满
> （前序消息还没释放）。
> 下面描述的"卡死"问题**主要在老版本**（`CanSendMessage` + `osWaitForever`）路径下
> 复现；新版以 `status=1` 的形式把"邮箱无空闲"暴露到日志上，
> 同样是物理层无 ACK 应答的征兆。

### 3.2 根因

**一句话总结**：bxCAN 控制器开启自动重传（NART=0）时，**没有 ACK 应答的发送会**无限重试，
**不触发任何完成回调也不触发错误回调**。`CanSendMessage` 在 `osSemaphoreAcquire` 上
**永久阻塞**，应用任务不再让出 CPU；与此同时，软件 I²C（`hi2c0`）和蜂鸣器
是 CPU 死等型外设，在被同一个高优先级 / 同优先级任务长期抢占时表现出"假死"。

**详细链路**：

1. **总线无应答者**（CAN 调试器未接入 / 节点未通电 / 终端电阻缺失 / 收发器未供电）
   - bxCAN 发送完一帧后**没有收到 ACK**，进入"自动重传"状态
   - **既不调用** `TxMailboxXCompleteCallback`，**也不调用** `HAL_CAN_ErrorCallback`
   - 邮箱**不会被硬件释放**，`sem_can1_tx` 永远等不到 `osSemaphoreRelease`
2. **`CanSendMessage` 永久阻塞**
   - `Bsp/Communication/interface_can.cpp` 中：
     ```cpp
     void CanSendMessage(CAN_context* canCtx, uint8_t* txData, CAN_TxHeaderTypeDef* txHeader)
     {
         osStatus semaphore_status;
         if (canCtx->handle->Instance == CAN1)
             semaphore_status = osSemaphoreAcquire(sem_can1_tx, osWaitForever);
         ...
     }
     ```
   - 第一次调用能拿到信号量（初始值 1）→ 调 `HAL_CAN_AddTxMessage` → 进入重传
   - 之后所有调用都阻塞在 `osSemaphoreAcquire`
3. **应用任务独占 CPU**
   - `ThreadCanTest` 任务体基本是"等 1 秒 + 刷 printf"
   - 刷 printf 走串口，CPU 占用不高，但**永远不被**任何 ISR 唤醒去释放信号量
   - 后续在 `Main()` 中 `oled.Init()` 走软件 I²C（`hi2c0`），调用 I²C 总线时序
     在 CPU 死等翻转 GPIO 时，被 `ThreadCanTest` 的 `printf` 打断 / 抢占
4. **OLED 表现为黑屏**
   - OLED 通过 `hi2c0`（软件 I²C）通讯，初始化序列需要数十 ms 连续占用 CPU
   - 在 `Main()` 还没创建 OLED 任务之前，初始化本身会被 printf 抢断
   - 即使 OLED 任务创建了，软件 I²C 在 I²C 总线空闲段被 `ThreadCanTest` 的 printf
     和 FreeRTOS tick 反复打断，会出现 `i2c_dev::write` 超时 → SSD1306 状态机卡死
5. **蜂鸣器不响**：`Main()` 上电鸣 3 声的循环里 `buzzer.Beep(800)` 也走 CPU 翻转 GPIO，
   一旦调度被上述链路长期打断，节奏就乱了

### 3.3 为什么接上 CAN 调试器会"自愈"

CAN 调试器一接入就相当于**给总线引入了一个标准的应答者**：

- **机制 A**：调试器启动后会**主动发送**状态帧（PCAN / CANable / 周立功等通用调试器
  默认行为），STM32 接收到帧 → `RxFifo0MsgPendingCallback` 进中断 →
  FreeRTOS 调度器对当前 CAN 任务做优先级评估 → 任务切换 → CPU 重新分配给 OLED
- **机制 B**：STM32 卡在重传的帧**重新尝试发送** → 调试器作为应答者
  回 ACK → 邮箱标记完成 → `TxMailboxXCompleteCallback` → 释放信号量
  → `CanSendMessage` 返回 → 后续正常
- **机制 C（更常见）**：调试器只"侦听"也会**持续向总线注入自己的查询/心跳帧**，
  这些帧的 ACK 也算"总线是活的"信号；STM32 端 bxCAN 的错误计数器不再增长，
  邮箱也不再"过载"，释放节奏恢复正常

> 关键不是调试器"帮 STM32 应答"，而是调试器**自身作为一个合法节点**让总线
> 时钟和 ACK 机制恢复工作。

### 3.4 当前代码的处理（临时）

`User/main.cpp::ThreadCanTest` 已经改为**直接用 HAL 接口发送**，绕开信号量：

```cpp
HAL_StatusTypeDef txStatus = HAL_CAN_AddTxMessage(&hcan1, &txHeader, txData, &txMailbox);
printf("[CanTest] #%lu: ID=0x%03X status=%d data=...\r\n",
       sendCount, txHeader.StdId, (int)txStatus, ...);
osDelay(1000);
```

- **优点**：任务不再被信号量卡死，每秒必出日志；CPU 不再被阻塞
- **代价**：若 `status == HAL_ERROR`（值为 1）说明 3 个发送邮箱全被前序重传消息占满
  ——这是"无 ACK"的**直接信号**，仍需在硬件层解决
- **代价 2**：3 个邮箱一旦全被锁死，后续消息会被 bxCAN 默默丢弃而**不会**报错
  （这是 STM32 HAL 的行为，需要自行检查 `CAN->TSR` 寄存器的 `TME` 位）

### 3.5 推荐的根治方案

按优先级推荐：

1. **加总线终端电阻**（120Ω，总线两端各一个，节点未供电时也保留）
2. **确保 CAN 收发器（TJA1050 / SN65HVD230 等）正确供电**（VCC + VIO）
3. **保证总线上至少有一个应答者**：
   - 长期方案：硬件上至少有一个从设备节点通电
   - 临时方案：接 CAN 调试器（PCAN、CANable、周立功 USB-CAN 等）启动侦听
4. **代码层加固**（独立于硬件修复）：
   - 把 `CanSendMessage` 里的 `osWaitForever` 替换为**带超时的等待**（如 100ms），
     失败时返回错误码而不是死等
   - 启用 bxCAN 的 **BUS-OFF 中断**，在 `TEC > 255` 时主动重启 CAN 控制器
   - 启用 **Error Warning 中断**，在 `TEC/REC > 96` 时打印告警
   - 启用 **Tx Mailbox Abort 回调**作为"放弃"事件的兜底出口

### 3.6 排查 Checklist

| 现象 | 检查项 |
| --- | --- |
| `[CanTest] status=1` 一直出现 | 总线无 ACK 应答；检查 3.5 节"根治方案" 1-3 |
| `[CanTest] status=0` 但 CAN 调试器收不到帧 | 主控板 → 收发器 → CAN 调试器之间物理连接 / 收发器供电 / 终端电阻 |
| `status=0` 调试器能收到 | 一切正常 |
| 没有任何 `[CanTest]` | 老版本 `CanSendMessage` 死锁，重新烧录并接上 CAN 调试器 / 升级到 HAL 直发版 |
| OLED 一直不显示 | `Main()` 顺序问题：`oled.Init()` 应放在所有可能刷 printf 的任务之前；或确认 `hi2c0` 走的是软件 I²C，CPU 抢占严重时考虑改为硬件 I²C（`hi2c1` 已被 MPU6050 占用） |
| 蜂鸣器不响 | 同样受 CPU 抢占影响；不要在 `ThreadCanTest` 高频 printf 期间调用 `buzzer.Beep()` |

---

## 4. 后续待办

- [ ] 把 `CanSendMessage` 改为带超时的同步发送
- [ ] 在 `HAL_CAN_ErrorCallback` 里打印错误码（`LEC` / `TEC` / `REC`）
- [ ] 启动 bxCAN 的 BUS-OFF 恢复处理
- [ ] OLED 走硬件 I²C（需要重新分配 I²C 总线）
- [ ] 替换 `ThreadCanTest` 为正式的 `can_protocol` 任务，集成到 `CommunicationTask`
