# SmartSort — 基于视觉识别的机械臂抓取分拣系统（主线代码仓）

本仓库为毕业设计主线工程仓库，集中管理核心源码与设计文档（已剔除历史备份、模型权重及大体积 STL 网格）。

## 目录结构

```text
SmartSort/
├── firmware/
│   └── arm-ctrl/           # STM32F405 主控主线固件（基于 ref-pid-tune 演进）
├── vision/
│   ├── hand_demo/          # 香橙派 AIpro（Ascend NPU）视觉推理与推流脚本
│   └── esp32-s3-cam/       # ESP32-S3 CAM 图像采集固件（Arduino，WiFi 配网 + /capture + MJPEG）
├── cloud/
│   └── video_demo/         # 阿里云公网服务端（Flask + Waitress + MJPEG 看板）
├── sim/                    # PyBullet 1:1 真机仿真环境（木子晓汶一代 CAD）
└── docs/                   # 设计文档与主控串口命令手册
```

### 文档索引

- [系统功能与架构设计文档](docs/系统功能与架构设计文档.md)
- [主控串口命令手册（v1.4 待验证版）](docs/主控串口命令手册.md) ← 日常调试、零点标定与 `#CAN_STAT` 诊断速查

## 主控固件（`firmware/arm-ctrl/`）

### 编译与烧录（Windows + STM32CubeCLT）

```powershell
$env:PATH="D:\software\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;D:\software\STM32CubeCLT_1.22.0\CMake\bin;D:\software\STM32CubeCLT_1.22.0\Ninja\bin;$env:PATH"
cd "D:\code\GraduationProject\SmartSort\firmware\arm-ctrl"
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build

# ST-Link 烧录
D:\software\STM32CubeCLT_1.22.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe `
  -c port=SWD mode=normal -w build/robot_arm_ctrl.hex -v -rst
```

### v1.4 待验证主控命令（TXOK 不等于执行成功）（USART1 115200，需带 `\r\n`）

| 命令 | 说明 |
|---|---|
| `#APPLY_HOME <0\|1..6>` | 将当前机械位置写入驱动板零点偏移并保存至 Flash（`0` 广播在线轴；使能/失能态均可用） |
| `#REBOOT` | 通过 CAN 广播重启驱动板并复位主控芯片（设零点后使多圈状态清零生效） |
| `#CAN_STAT` | CAN1 逐帧 TXOK、超时/迟到统计与硬件 `TEC/REC`（框内确认不等同设备已执行） |
| `!HOME` / `!RESET` | 非阻塞慢速安全移动至 L 形零位 `(0,0,90,0,0,0)` / 折叠态 `(0,-73,180,0,0,0)`（随时可 `!STOP`） |

> 完整命令清单、6 轴实测参数（减速比 `50/50/50/50/50/1`、拨码开关、两套角度坐标系）详见 [主控串口命令手册](docs/主控串口命令手册.md)。

### 折叠态零位标定四步法（最安全、无运动）

1. **断电手动摆姿**：将机械臂手动摆至折叠休眠态 `REST_POSE (0, -73, 180, 0, 0, 0)`（大臂后仰 -73° 靠稳，小臂折叠平趴在上方，J1/J4/J5/J6 居中）。
2. **上电**：接通 24V 电源（无需 `!START`，电机保持断力自由状态；如需确认在线节点可等待启动日志或先看串口输出）。
3. **写零点**：串口发送 `#APPLY_HOME 0`，确认返回 `ok APPLY_HOME ALL (.../6 confirmed)`（仅 TXOK，不等同于已写入）。
4. **重启生效**：串口发送 `#REBOOT`（或手动断电重启一次），完成零点标定。

## 仿真环境（`sim/`）

**Windows 免安装版**：在 [Releases](https://github.com/657rush/SmartSort/releases/tag/sim-v1.0) 下载 `MuziSim_Portable_Win64.zip`（约 48.5 MB），解压后双击 `MuziSim.exe`，无需安装 Python。源码仓库不重复提交该 ZIP，避免每次打包都让 Git 历史膨胀。

`sim/model_a_dummy/meshes/` 已随仓库提交（29 个 STL，约 47 MB），克隆后无需重新生成网格，可直接运行仿真：

```powershell
# 需已安装 arm_sim Conda 环境（Python 3.10 + pybullet + numpy + pillow + trimesh）
$env:PATH="C:\Programs\miniconda3\envs\arm_sim;C:\Programs\miniconda3\envs\arm_sim\Library\bin;C:\Programs\miniconda3\envs\arm_sim\Scripts;$env:PATH"
python sim\run_sim.py              # 交互式 3D 界面
python sim\run_sim.py --headless   # 无头验收并生成 preview_muzi_v1.png
```

如需从原始 CAD 重新生成网格（需保留 `../research/dummy/model/A/STL文件（全）/`）：

```powershell
python sim\build_model_a_urdf.py
```

也可直接运行 `sim\启动木子仿真.bat`（脚本内的 Python 路径按本机环境硬编码，换机需修改）。

### 新版图形界面与摄像头

- **真正的单窗口界面（原生 OpenGL 60fps）**：左侧 Tk 控制台与右侧 3D 视口都在同一个窗口里，任务栏/Alt-Tab 只有一个窗口。PyBullet 的 GLFW 窗口被真正 `SetParent` 嵌入为右侧子视口，由原生 OpenGL 直接渲染（高分辨率、带阴影/抗锯齿，约 60fps，告别旧版离屏取帧的 14fps 卡顿与发灰画面）。3D 视口由 Tk 容器接管鼠标：左键旋转、右键平移、滚轮缩放、双击复位。为避免运行中缩放 GL 子窗口与俯拍预览取帧争用同一渲染上下文造成卡死，主窗口采用按屏幕自动适配的固定尺寸。
- 虚拟俯拍摄像头预览以 10Hz 硬件 OpenGL 刷新（300×225 等比居中显示），可在预览图上左键拖动旋转、右键拖动平移、滚轮升降，或用数值框直接设置位置 X/Y/Z (mm)、倾角、偏航与 FOV；3D 视口用青色球体和视锥线框显示摄像头位姿。位姿自动保存到 `sim/config/camera.json`，下次启动自动恢复。地面模型使用 `sim/assets/` 内置资源，不再依赖 `pybullet_data`。
- `sim/sim_config.py` 负责路径解析、摄像头配置与首次运行的渲染显卡选择（写入 Windows 按程序图形首选项，后续自动沿用；`--gpu-reset` 可重新选择）。
- 若程序放在中文路径（如桌面）下运行，PyBullet 无法直接加载中文路径资源，`sim_config.py` 会自动把模型/地面缓存到 `%LOCALAPPDATA%\MuziSim\runtime` 的纯英文路径后再加载。
- 可用 PyInstaller 打包免安装 Windows 便携版（onedir + windowed，把 `model_a_dummy`、`assets` 作为数据目录打入），无需安装 Python 即可双击运行。
