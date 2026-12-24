# SmartSort 5 轴姿态 + J6 机械夹爪版主控固件 (`arm-ctrl-5dof`)

本目录与 6 轴原版 [`../arm-ctrl/`](../arm-ctrl/) **完全独立**，适用于将 **J6（直驱 `1:1`，正角夹紧）改造成机械夹爪** 后的整机控制。原 6 轴完整版固件未作任何修改。

## 实测夹爪参数（`User/gripper_config.h`，2026-12-24 已标定）

采用工业标准零点约定：**`0°` = 两指闭合抵住（`0 mm` 硬限位唯一基准），正角 = 张开（`0~4160°` ≈ `0~121.6 mm`）**。
已录入实机 7 点单调递增标定表（`0°→0mm, 600°→20mm, 2400°→76mm, 3480°→107mm, 3840°→116mm, 4020°→120mm, 4200°→122mm`）：

| 常量 | 含义 | 实测值 |
|---|---|---|
| `OPEN_WIDTH_MM` | 全开最大开口宽度 (mm) | `122.0f` |
| `MM_PER_REV` | 全程平均每正转 `360°` 开口变化量 (mm/圈，换算用 7 点 LUT) | `10.46f` |
| `MAX_OPEN_DEG` | 安全最大张开角 `MAX_OPEN_DEG` (°)（距 `4200°` 全开留 `40°` 余量） | `4160.0f` |
| `LENGTH_MM` | J6 法兰端面到指尖抓取中心的轴向长度 `L_grip` (mm) | `110.0f` |

## 与 6 轴原版 (`arm-ctrl/`) 的核心差异

1. **DH 腕长补偿**：`TOTAL_WRIST_M = 0.072f + LENGTH_MM / 1000.0f`，避免 `@x,y,z` 抓偏/撞桌。
2. **J6 与姿态运动彻底解耦**：
   - `MoveJoints` / `MoveJ` / `MoveL` / `Homing` / `Resting` / `IsMoving` 均只驱动、校验与等待 `J1–J5`；
   - `MoveL` 逆解限位、FK 复核与最近解选择均屏蔽 `J6`，下发时冻结夹爪当前角度；
   - `UpdateJointPose6D()` 计算 `#GETLPOS` 时将 `J6` 置 `0`，防止夹爪多圈角污染欧拉角。
3. **零点保护**：`#APPLY_HOME 0` 仅写 `J1–J5` 姿态轴零点；夹爪零点独立使用 `#APPLY_HOME 6`。
4. **保护驱动板 Flash 寿命**：新增 `CtrlStepMotor::SetCurrentLimitTransient()`（CAN `0x12`, `buf[4]=0`），动态限流仅写驱动板 RAM。
5. **新增夹爪力反馈指令（USART1）**：
   - `#GRIP_CFG`：查询当前编译进去的 4 项夹爪参数与总腕长（失能态亦可查）
   - `#GRIP [deg] [current_A]`：防损限流夹紧，自动判定 `GRIP_OK` / `GRIP_EMPTY`
   - `#GRIP_WIDTH <width_mm> [current_A]`：按开口宽度线性换算闭合角后夹紧
   - `#RELEASE [open_deg]`：恢复默认电流并松开至目标开角（默认 `0°`）

## 编译与烧录（Windows + STM32CubeCLT）

```powershell
$env:PATH="D:\software\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;D:\software\STM32CubeCLT_1.22.0\CMake\bin;D:\software\STM32CubeCLT_1.22.0\Ninja\bin;$env:PATH"
cd firmware\arm-ctrl-5dof
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build

# ST-Link 烧录（产物名为 robot_arm_ctrl_5dof.hex，与 6 轴版区分）
D:\software\STM32CubeCLT_1.22.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe `
  -c port=SWD mode=normal -w build\robot_arm_ctrl_5dof.hex -v -rst
```
