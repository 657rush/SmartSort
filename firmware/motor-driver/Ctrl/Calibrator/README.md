# 编码器自动校准（Encoder Calibration）文档

> 本文档梳理 `stepper_motor_driver` 工程中编码器自动校准的完整流程、原理与实现细节，便于二次开发与故障排查。

## 目录

- [§0 关键概念速览](#0-关键概念速览先看这里)
  - [§0.1 LUT 是什么](#01-查找表lut是什么)
  - [§0.2 编码器分辨率的作用](#02-编码器分辨率有什么用)
  - [§0.3 为什么要存 16384 个位置](#03-为什么要存-16384-个位置这是-lut-在本项目的具体应用)
  - [§0.4 256 细分与 LUT 的关系](#04-那-256-细分soft_divide_num干嘛的)
  - [§0.5 Flash 存储地址](#05-flash-存储地址重要)
- [§1 校准目的](#1-校准目的)
- [§2 关键参数](#2-关键参数)
- [§3 校准状态机](#3-校准状态机)
- [§4 各阶段详解](#4-各阶段详解)
- [§5 环形数据校验](#5-核心算法环形数据校验)
- [§6 数据校验：CalibrationDataCheck()](#6-数据校验calibrationdatacheck)
- [§7 LUT 生成与写入](#7-lut-生成与写入)
- [§8 完整时序图](#8-完整时序图)
- [§9 常见故障与排查](#9-常见故障与排查)
- [§10 相关源文件](#10-相关源文件)
- [§11 调试小贴士](#11-调试小贴士)

---

## 0. 关键概念速览（先看这里）

### 0.1 LUT（Look-Up Table，查找表）是什么？

**用空间换时间**：把复杂函数 `y = f(x)` 预先算好存成数组，运行时直接 `y = arr[x]`，**0.05 μs** 完成一次查表（一次内存访问）。

```cpp
// 没有 LUT：每次都做复杂运算
int y = someComplexFormula(x);

// 有 LUT：直接查表
int y = lut[x];
```

MCU 上 LUT 非常常见，因为：
1. MCU 没有 FPU，复杂运算太慢
2. Flash 便宜（32KB 几乎不花钱）
3. 控制环 20kHz，每次查询必须在 50μs 内完成

### 0.2 编码器分辨率有什么用？

**分辨率 = 14 位 = 2^14 = 16384**：编码器一圈能输出 16384 个不同位置值（0、1、2、...、16383）。

类比：
- 钟表秒针 = 60 步/圈（6 位）
- MT6816 = 16384 步/圈
- 高端光学编码器 = 23 位 = 8388608 步/圈

**分辨率越高，位置反馈越精细**：
```
14 位 ÷ 200 整步 = 81.92 步/整步
→ 电机走 1 个机械步（1.8°），编码器输出 82 次变化
→ 闭环 FOC 用这 82 步精确控制转子位置
```

如果分辨率只有 10 位（1000 步/圈），每整步只有 5 步，**根本控制不住转子的微小抖动**。

### 0.3 为什么要存 16384 个位置？（这是 LUT 在本项目的具体应用）

**问题本质**：编码器说"转子在这里"，但**它说的不一定是真的**。

**理想情况**（编码器完美）：机械角与编码器角成完美线性关系，**不需要 LUT**。

**现实情况**（磁编码器 + 安装误差 + 磁场不均）：
```
真实机械角 0°     →  原始角 120   （磁铁装歪了，零点偏移到 120）
真实机械角 1.8°   →  原始角 195   （磁场不均，本来该是 82）
真实机械角 5.4°   →  原始角 340   （本来该是 246）——咦，跨度 50，不是 82！
真实机械角 7.2°   →  原始角 432
...
```

如果**不用 LUT**直接闭环：
- 转一圈内"有些地方走得快、有些地方走得慢"（速度波动）
- 抖动、噪音、扭矩脉动
- 严重时失步

**LUT 的作用**：校准时**实际测出**每个原始角对应的真实机械角，存成表：

| 原始角 rawAngle（编码器读数）| 校准后角 rectifiedAngle（真实机械位置）|
|------|------|
| 0 | 3510（机械上其实是 24.7°） |
| 120 | 0（磁铁零点 = 机械 0°） |
| 121 | 82（机械 1.8°） |
| ... | ... |
| 16383 | 51041（机械 359.7°） |

运行时直接查表：
```cpp
uint16_t raw = encoder.readRaw();      // 0~16383
uint16_t real = lut[raw];              // 0~51199，查表得到真实机械角
motor.setPosition(real);
```

**一句话总结 LUT 在本项目中的角色**：把"未知且不规则的误差函数"**预先算好存起来**，让运行时只需 0.05 μs 就能得到准确的位置反馈。

### 0.4 那 256 细分（SOFT_DIVIDE_NUM）干嘛的？

这是另一个**独立的精度提升层**，与 LUT 互补：

| 层 | 解决什么问题 | 是否需要存储 |
|---|------|------|
| **编码器 LUT** | 编码器"读数不准" | 32KB Flash |
| **256 细分（FOC）** | 整步驱动产生电流阶梯波、抖动噪音 | 无需存储（运行时计算） |

**为什么需要 256？** FOC 用正弦波驱动电机。如果只有 200 整步/圈，电流是"楼梯波"，电机抖动厉害；细分 256 后变成 51200 步/圈，电流近似正弦波。

**两者配合**：
```
编码器原始角 (14位, 16384)
   ↓ LUT 查表
机械位置 (粗, ~82步/整步)
   ↓ 256 倍细分内插
电角度 (细, 51200 步/圈)
   ↓ FOC 矢量控制
两相正弦电流
   ↓
电机平稳旋转
```

### 0.5 Flash 存储地址（重要！）

LUT 存放在 STM32 内部 Flash 的专用分区：

| 项目 | 值 | 来源 |
|------|-----|------|
| 起始地址 | **`0x08017C00`** | `STOCKPILE_APP_CALI_ADDR` |
| 大小 | **`0x8000` = 32768 字节 = 32KB** | `STOCKPILE_APP_CALI_SIZE` |
| 结束地址 | **`0x0801FC00`** | 起始 + 大小 |
| 数据格式 | 16384 × `uint16_t` | 实际写入 16384 条 2 字节数据 |
| 写入接口 | `Stockpile_Flash_Data_Write_Data16()` | 在 `encoder_calibrator_stm32.cpp` 中调用 |

完整 Flash 分区（来自 `stockpile_config.h`）：

| 区域 | 起始地址 | 大小 | 用途 |
|------|---------|------|------|
| APP_FIRMWARE | `0x08000000` | 47KB | 应用程序 |
| APP_CALI（**LUT**） | `0x08017C00` | **32KB** | 编码器校准表 |
| APP_DATA | `0x0801FC00` | 1KB | 配置数据（BoardConfig_t） |

> ⚠️ **注意**：很多读者会误以为 LUT 存的是 51200 个值（51200 × 2 = 100KB）。**实际上 LUT 长度由编码器分辨率决定（16384），与电机细分无关**。细分 256 是运行时通过 LUT 查表结果再做内插的精度，与 LUT 大小无关。

---

## 1. 校准目的

步进电机在闭环控制中需要**精确的转子位置反馈**，而单对极磁编码器（如 MT6816，14 位，16384 状态/圈）会存在以下偏差：

1. **零点偏移**：编码器安装时磁铁零位与电机 A 相电气零位不重合。
2. **非线性**：磁铁磁场分布不均、磁铁偏心、ADC 量化误差等，导致"原始角度 → 真实机械角度"映射不是线性的。
3. **机械间隙**：步进电机齿轮箱/轴承存在反向间隙，正向与反向旋转读数会有几十个 LSB 的差异。

校准就是生成一张**查找表（LUT）**：

```
原始角度 (0~16383) ──查找表──> 校准后角度 (0~51199，即 MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS)
```

校准后闭环运行时，只需用 `rawAngle` 索引 LUT 即可获得准确的机械角度。

---

## 2. 关键参数

| 常量 | 值 | 含义 |
|------|----|------|
| `MOTOR_ONE_CIRCLE_HARD_STEPS` | 200 | 1.8° 步进电机一圈的整步数 |
| `SOFT_DIVIDE_NUM` | 256 | FOC 细分数，每整步再细分为 256 份 |
| `MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS` | 51200 | 电机一圈的总电角度步数 = 200 × 256 |
| `RESOLUTION` | 16384 (2^14) | 编码器分辨率 |
| `SAMPLE_COUNTS_PER_STEP` | 16 | 每个机械步采样次数（用于降噪平均） |
| `AUTO_CALIB_SPEED` | 2 | 准备阶段步进增量 |
| `FINE_TUNE_CALIB_SPEED` | 1 | 测量阶段步进增量 |
| `caliCurrent` | 2000 mA | 校准时施加的 FOC 电流（建议 ≤ 2000mA 防止过热） |

---

## 3. 校准状态机

`EncoderCalibratorBase` 通过一个 7 态状态机驱动整个流程：

```
       ┌───────────────────┐
       │  CALI_DISABLE     │ ◀──────────────────┐
       └────────┬──────────┘                    │
                │ isTriggered=true              │
                ▼                               │
       ┌───────────────────┐                    │
       │  CALI_FORWARD_    │  旋转一圈（粗调）  │
       │  PREPARE          │  找到编码器零位     │
       └────────┬──────────┘                    │
                ▼                               │
       ┌───────────────────┐                    │
       │  CALI_FORWARD_    │  旋转一圈（精调）  │
       │  MEASURE          │  正向采集 200 步    │
       └────────┬──────────┘                    │
                ▼                               │
       ┌───────────────────┐                    │
       │  CALI_BACKWARD_   │  继续前进 20 步    │
       │  RETURN           │  压紧机械间隙       │
       └────────┬──────────┘                    │
                ▼                               │
       ┌───────────────────┐                    │
       │  CALI_BACKWARD_   │  反向旋转 20 步    │
       │  GAP_DISMISS      │  消除间隙           │
       └────────┬──────────┘                    │
                ▼                               │
       ┌───────────────────┐                    │
       │  CALI_BACKWARD_   │  旋转一圈（精调）  │
       │  MEASURE          │  反向采集 200 步    │
       └────────┬──────────┘                    │
                ▼                               │
       ┌───────────────────┐                    │
       │  CALI_CALCULATING │  停机；主循环处理   │
       │                   │  数据校验+写 Flash  │
       └────────┬──────────┘                    │
                │ HAL_NVIC_SystemReset()        │
                └───────────────────────────────┘
```

### 3.1 触发方式

```cpp
encoderCalibrator.isTriggered = true;   // 置 1 后，20kHz 中断将进入状态机
```

典型触发：
- 上电检测到两键同时按下（`button1.IsPressed() && button2.IsPressed()`）
- 长按按钮事件
- CAN/串口指令

### 3.2 状态机执行环境

| 阶段 | 执行位置 | 频率 |
|------|----------|------|
| 状态切换 / FOC 输出 | `Tick20kHz()` | 20kHz（TIM4 中断） |
| 数据校验 / 写 Flash | `TickMainLoop()` | 主循环（约 1kHz） |

---

## 4. 各阶段详解

### 4.1 CALI_FORWARD_PREPARE（正向准备）

**目标**：用开环 FOC 把电机从当前位置拉到编码器 0° 附近，让后续精调阶段走一个完整机械周期。

**操作**：
```
goPosition = MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;  // 51200
goPosition += AUTO_CALIB_SPEED;                 // 步进 +2
SetFocCurrentVector(goPosition, caliCurrent);
直到 goPosition == 2 * 51200 = 102400  →  完成一圈
```

**为什么不直接发命令闭环旋转？**
闭环旋转在编码器未校准时无法定位，所以用开环 FOC 矢量角 + 恒定电流，靠"电角度推着转"做粗调。

### 4.2 CALI_FORWARD_MEASURE（正向测量）

**目标**：在每个机械整步边界，采集 16 个编码器原始角，取平均后存入 `sampleDataAverageForward[i]`。

**采样触发条件**：`(goPosition % SOFT_DIVIDE_NUM) == 0`，即每走 256 个电角度（1 个机械步）采一次。

**存储位置**：
```cpp
stepIndex = (goPosition - MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS) / SOFT_DIVIDE_NUM;
sampleDataAverageForward[stepIndex] = CycleDataAverage(...);
```

`stepIndex` 范围 `0 ~ 199`（200 个整步）。

### 4.3 CALI_BACKWARD_RETURN（反向返回前的正向过冲）

**目标**：正向再多走 20 整步（5120 个电角度），为下一步"消除间隙"做准备。

```cpp
goPosition += FINE_TUNE_CALIB_SPEED;  // +1
if (goPosition == 2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS + SOFT_DIVIDE_NUM * 20)
    → state = CALI_BACKWARD_GAP_DISMISS;
```

### 4.4 CALI_BACKWARD_GAP_DISMISS（消除间隙）

**目标**：反向走 20 整步，把齿轮箱/轴承里的"正向过冲"压回去，确保接下来的反向测量从稳定位置开始。

```cpp
goPosition -= FINE_TUNE_CALIB_SPEED;  // -1
if (goPosition == 2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS)
    → state = CALI_BACKWARD_MEASURE;
```

### 4.5 CALI_BACKWARD_MEASURE（反向测量）

与 4.2 对称，反向走一圈，存到 `sampleDataAverageBackward[i]`。

### 4.6 CALI_CALCULATING（数据处理）

状态机置为 `CALI_CALCULATING` 后：
- 20kHz 中断里 `SetFocCurrentVector(0, 0)` —— 停机
- 主循环 `TickMainLoop()` 中进入"数据校验+生成 LUT+写 Flash"流程

---

## 5. 核心算法：环形数据校验

MT6816 原始角度是 14 位环形空间（0~16383），首尾相邻。校准中所有差值/平均运算必须考虑**绕回**。

### 5.1 CycleSubtract（环形减法）

```cpp
int32_t CycleSubtract(int32_t _a, int32_t _b, int32_t _cyc) {
    int32_t sub_data = _a - _b;
    if (sub_data >  (_cyc >> 1)) sub_data -= _cyc;   // 正向绕回
    if (sub_data < (-_cyc >> 1)) sub_data += _cyc;   // 反向绕回
    return sub_data;
}
```

例如：周期 16384 中，`CycleSubtract(1, 16380, 16384) = 1 - 16380 + 16384 = 5`（走的是 16380→16383→0→1 的"短路径"）。

### 5.2 CycleAverage（环形平均）

```cpp
int32_t CycleAverage(int32_t _a, int32_t _b, int32_t _cyc) {
    int32_t sub = _a - _b;
    int32_t ave = (_a + _b) >> 1;
    if (abs(sub) > (_cyc >> 1)) {       // 跨越零点
        if (ave >= (_cyc >> 1)) ave -= (_cyc >> 1);
        else                     ave += (_cyc >> 1);
    }
    return ave;
}
```

用于把正/反向两次测量**取平均**，消除机械间隙带来的偏差。

### 5.3 CycleDataAverage（带绕回的平均）

对一个步进内的 16 次采样做平均，以第 0 个为基准判断其他采样是否跨越了编码器零点。

---

## 6. 数据校验：CalibrationDataCheck()

整个校准正确性的"守门员"，主循环里被调用一次。流程：

### 步骤 1：正反向平均

```cpp
for (count = 0; count < 201; count++)
    sampleDataAverageForward[count] = CycleAverage(forward[count], backward[count], RESOLUTION);
```

### 步骤 2：方向检测

```cpp
subData = CycleSubtract(sampleDataAverageForward[1], sampleDataAverageForward[0], RESOLUTION);
goDirection = subData > 0;  // true=正向，false=反向
```

**关键**：用**第一步的差值**判断方向，避开首尾差值在跨越编码器零点时的歧义性。

### 步骤 3：连续性检查

遍历 200 步，确保每步增量：
- 在 `[calibSampleResolution/2, calibSampleResolution*3/2]` 范围内（`calibSampleResolution = 81`）
- 不为 0
- 与 `goDirection` 方向一致

任一不满足 → `CALI_ERROR_AVERAGE_CONTINUTY`

### 步骤 4：零点检测

编码器读数从 16383 跳到 0 的位置就是**编码器零点**。在 200 步中应该**有且仅有 1 个**这样的回跳点（`step_num == 1`），并记录：
- `rcdX`：回跳发生的步号
- `rcdY`：在 `rcdX` 步内、跳变前还剩多少编码器单位

否则 → `CALI_ERROR_PHASE_STEP`

### 步骤 5：错误码

| errorCode | 含义 |
|-----------|------|
| 0 | `CALI_NO_ERROR` |
| 1 | `CALI_ERROR_AVERAGE_DIR` —— 方向检测或一致性失败 |
| 2 | `CALI_ERROR_AVERAGE_CONTINUTY` —— 数据连续性异常 |
| 3 | `CALI_ERROR_PHASE_STEP` —— 零点数量异常 |
| 4 | `CALI_ERROR_ANALYSIS_QUANTITY` —— 生成的 LUT 条数 ≠ 16384 |

---

## 7. LUT 生成与写入

校验通过后，根据 `goDirection` 选择**正序**或**反序**插值，遍历 200 步之间的所有原始角度值，生成 `rawAngle → rectifiedAngle` 的映射。

### 7.1 核心思想

每两个相邻机械步 `stepX` 和 `stepX+1` 之间，编码器跨越 `dataI32` 个原始角度单位（≈81），对应 `SOFT_DIVIDE_NUM = 256` 个电角度步进。把这个区间**线性细分成 256 份**：

```cpp
for (stepY = 0; stepY < dataI32; stepY++) {
    dataU16 = SOFT_DIVIDE_NUM * stepX + SOFT_DIVIDE_NUM * stepY / dataI32;
    WriteFlash16bitsAppend(dataU16);
}
```

### 7.2 Flash 存储

LUT 写入 STM32 内部 Flash 的 `STOCKPILE_APP_CALI` 分区，**完整地址与分区表见 [§0.5](#05-flash-存储地址重要)**。

写入流程：
- 入口：`encoder_calibrator_stm32.cpp::WriteFlash16bitsAppend()` 调用 `Stockpile_Flash_Data_Write_Data16()`
- 数量：`resultNum = 16384`（与编码器分辨率一致，由 `RESOLUTION` 决定）
- 数据格式：16384 个 `uint16_t`（校准后电角度 0~51199）
- 初始值检查：`MT6816Base::Init()` 中遍历 LUT，若全为 `0xFFFF` 则视为未校准

---

## 8. 完整时序图

```
上电 ──▶ 等待触发
   │ isTriggered = true
   ▼
20kHz 中断循环：
   FORWARD_PREPARE  ─▶  goPosition 51200 → 102400  (粗调1圈)
   FORWARD_MEASURE  ─▶  每 256 电角度采 1 次 → sampleDataAverageForward[0..199]
   BACKWARD_RETURN  ─▶  +5120 电角度
   GAP_DISMISS      ─▶  -5120 电角度
   BACKWARD_MEASURE ─▶  每 256 电角度采 1 次 → sampleDataAverageBackward[0..199]
   CALCULATING      ─▶  停机（FOC=0,0）

主循环检测到 CALI_CALCULATING：
   ├─ CalibrationDataCheck()         校验
   ├─ 生成 LUT（线性插值）
   ├─ ClearFlash() + BeginWriteFlash() + 写入 16384 项
   ├─ EndWriteFlash()
   ├─ rectifyValid = true
   └─ HAL_NVIC_SystemReset()         复位后 LUT 生效
```

---

## 9. 常见故障与排查

### 9.1 `CALI_ERROR_AVERAGE_DIR` (errorCode=1)

**可能原因**：
- 方向检测公式与逐步检查方向**符号不一致**（早期 bug：`CycleSubtract(sample[0], sample[199])` 与 `CycleSubtract(sample[n], sample[n-1])` 语义相反）
- 校准电流过小，电机堵转无法移动
- 编码器 SPI 通信异常

**解决方法**：
- 方向检测改用**第一步差值**（已修复）
- 适当增大 `caliCurrent`（推荐 1500~2000mA）
- 增大 `caliCurrent` 后**必须降回 2000mA**以下，否则 TB67H450 过热（实测 >65°C 时输出失真，电机抖动）

### 9.2 `CALI_ERROR_AVERAGE_CONTINUTY` (errorCode=2)

**可能原因**：单步增量超过 `calibSampleResolution*3/2 ≈ 121`，或小于 40。

**排查**：
- 检查编码器磁铁是否松动/偏心
- 检查 FOC 电流是否稳定
- 用示波器观察编码器 SPI 时序

### 9.3 `CALI_ERROR_PHASE_STEP` (errorCode=3)

**可能原因**：找到 0 个或多于 1 个编码器零点。

**排查**：
- 编码器安装位置异常（与电机错位）
- 编码器读数有丢码

### 9.4 电机在校准中"抖"

**根本原因**：校准电流过大，TB67H450 芯片过热 → 输出电流失真 → 力矩脉动。

**实测数据**：
| 校准电流 | 校准结束温度 | 现象 |
|---------|------------|------|
| 2000 mA | ~33°C | 正常 |
| 3000 mA | ~67°C | 后半段明显抖动 |

**建议**：保持 `caliCurrent ≤ 2000mA`。

### 9.5 校准完成后电机不闭环

检查：
- `MT6816Base::Init()` 中 `rectifyValid` 是否被置为 `true`
- `BOARD_DATA.canNodeId` 节点 ID 是否正确
- LUT 区域 `STOCKPILE_APP_CALI` 是否被意外擦除

---

## 10. 相关源文件

| 文件 | 角色 |
|------|------|
| [encoder_calibrator_base.h](../Ctrl/Calibrator/encoder_calibrator_base.h) | 校准器基类，定义状态机/数据结构 |
| [encoder_calibrator_base.cpp](../Ctrl/Calibrator/encoder_calibrator_base.cpp) | 校准器基类实现（核心算法） |
| [encoder_calibrator_stm32.h](../Port/Calibrator/encoder_calibrator_stm32.h) | STM32 端口子类，定义 Flash 读写接口 |
| [encoder_calibrator_stm32.cpp](../Port/Calibrator/encoder_calibrator_stm32.cpp) | STM32 端口实现 |
| [mt6816_base.h](../Ctrl/Encoder/mt6816_base.h) | MT6816 编码器基类 |
| [mt6816_base.cpp](../Ctrl/Encoder/mt6816_base.cpp) | 编码器读取与 LUT 查询 |
| [stockpile_f103cb.h](../Port/Memory/stockpile_f103cb.h) | Flash 读写驱动 |
| [stockpile_config.h](../Port/Memory/stockpile_config.h) | Flash 分区表（含 `STOCKPILE_APP_CALI` 32KB 校准区） |
| [configurations.h](../User/configurations.h) | `BoardConfig_t` 定义（含 `calibrationCurrent` 字段） |
| [main.cpp](../User/main.cpp) | 触发逻辑 + 中断分发 |

---

## 11. 调试小贴士

### 11.1 推荐的串口日志解读顺序

配合 `encoder_calibrator_base.cpp` 中已埋设的调试日志，串口应依次看到：

1. `Encoder Calibration Start` + `caliCurrent = X mA`（入口）
2. `CALI_FORWARD_PREPARE Complete!!` + `>>> ENTER FORWARD_MEASURE`（粗调结束）
3. `FWD sample: step=0/199, raw=..., avg=...`（每隔 50 步打印一次，共 8 行）
4. `CALI_FORWARD_MEASURE Complete!!` + `>>> ENTER BACKWARD_RETURN`（正向结束）
5. `CALI_BACKWARD_RETURN Complete!!` + `>>> ENTER GAP_DISMISS`（过冲结束）
6. `CALI_BACKWARD_GAP_DISMISS Complete!!` + `>>> ENTER BACKWARD_MEASURE`（消隙结束）
7. `BWD sample: step=0/199, raw=..., avg=...`（每隔 50 步打印一次，共 8 行）
8. `CALI_BACKWARD_MEASURE Complete!!` + `>>> ENTER CALCULATING`（反向结束）
9. `Averaged forward+backward: key samples ->`（平均后的 5 个关键值）
10. `Direction check: subData=...` + `goDirection=...`（方向判定）
11. `Continuity check passed for 199 steps`（连续性通过）
12. `Zero point #1: count=148, rcdX=148, rcdY=18, subData=...`（零点检测）
13. `========== DataCheck Passed ==========`（校验通过）
14. `LUT build: rcdX=148, rcdY=18, goDirection=1`（LUT 参数）
15. `LUT key samples (rawAngle -> rectifiedAngle):`（5 个特征位置数据）
16. `Flash write completed, resultNum=16384, RESOLUTION=16384`（写入完成）
17. `Verifying Flash content ...` + 5 行回读对比（Flash 校验）
18. `SUCCESS: Calibration data valid, triggering reset...`（成功！）

### 11.2 关键日志阈值表

| 阶段 | 正常值 | 异常表现 |
|------|------|--------|
| `caliCurrent` | 1500~2500 mA | >3000 mA 容易过热 |
| `avg[0] vs avg[199]` 差值 | ≈ 16384 或 ≈ -16384 | 不一致 → 零点跨越问题 |
| `subData`（方向检测） | 与 `goDirection` 一致 | 不一致 → 方向错 |
| `rcdX` | 在 `[100, 110]` 区间 | 偏离太多 → 磁铁偏心 |
| `rcdY` | 在 `[0, 30]` 区间 | 太大 → 零点偏移严重 |
| `resultNum` | = 16384 | 不等 → LUT 生成异常 |
| Flash 回读 | 与 built 一致 | MISMATCH → 写入失败 |

### 11.3 其它调试手段

- **查看实时数据**：在 `CalibrationDataCheck()` 中临时启用被注释的 `printf` 段，输出每步的 `sampleDataAverageForward[i]`
- **跳过 LUT 写入验证算法**：把 `ClearFlash()` 之后的所有 `WriteFlash16bitsAppend()` 注释掉，先看 `resultNum` 是否等于 16384
- **手动跑开环 FOC**：用 `encoderCalibrator.VelocityControl()` 替换 `Tick20kHz()` 的调用，看电机是否能稳定旋转
- **读取 LUT 验证**：在 `MT6816Base::Init()` 后加 `for(i) printf("%d ", quickCaliDataPtr[i]);`，确认查找表已正确写入
