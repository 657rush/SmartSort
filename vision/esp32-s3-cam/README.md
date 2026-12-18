# ESP32-S3 CAM 图像采集固件（`Esp32S3Cam-Config.ino`）

毕业设计视觉链路的图像采集端（ESP32-S3 版本），单文件 Arduino 工程，提供 WiFi 配网、MJPEG 推流与单帧抓图接口。

## 目标硬件

| 项 | 值 |
|---|---|
| 模组 | ESP32-S3-WROOM-1-N16R8 CAM（16MB Flash + 8MB OPI PSRAM） |
| 摄像头 | OV3660（同时兼容 OV2640，SCCB 自动探测） |
| 接口 | 24P DVP 并口，板载引脚已在源码内联定义 |
| 串口 | USB-CDC（OTG）与 UART0 双口日志输出，115200 |

主要引脚：`XCLK=15`、`SIOD=4`、`SIOC=5`、`VSYNC=6`、`HREF=7`、`PCLK=13`、`Y2..Y9 = 11,9,8,10,12,18,17,16`。

## 编译与烧录（Arduino IDE）

1. 用 Arduino IDE 打开 `Esp32S3Cam-Config/Esp32S3Cam-Config.ino`（需安装 esp32 官方开发板支持包）。
2. 开发板选择 **ESP32S3 Dev Module**，并确认以下选项：
   - **Flash Size**: 16MB (128Mb)
   - **PSRAM**: **OPI PSRAM**（必须开启，否则页面会红字提示并降级为 CIF）
   - **USB CDC On Boot**: Enabled（OTG 口可直接看日志）
   - **Partition Scheme**: 16M Flash (3MB APP/9.9MB FATFS) 或 Huge APP（避免默认 1.3MB 分区不够用）
3. 选择对应端口上传。上电后串口会打印 `reset reason / Flash / PSRAM` 及 IP。

## WiFi 配网

- 首次上电或已保存 WiFi 连接失败时，板子开启热点 **`ESP32-S3-CAM`**，密码 **`123456789`**。
- 手机/电脑连接该热点后访问 `http://192.168.4.1`，在配网页填入 2.4GHz WiFi 的 SSID 和密码（支持 `@` 等特殊字符）。
- 配网成功后凭证保存在 NVS（`wifi` 命名空间），掉电不丢；后续上电优先直连已保存 WiFi，失败才回退热点。

## HTTP 接口

| 端口 | 路径 | 说明 |
|---|---|---|
| 80 | `/` | 配置与预览页面（显示 IP、RSSI、PSRAM 状态） |
| 80 | `/capture` | **单帧 JPEG 抓图**（香橙派视觉推理取图入口） |
| 80 | `/set?framesize=&quality=&vflip=&hmirror=&ae_level=&xclk=` | 运行时调参 |
| 80 | `/status` | JSON 状态：`ip / rssi / ps / psram` |
| 80 | `/wifi_config` | POST 配网表单 |
| 80 | `/stream` | 302 重定向到 `:81/stream` |
| 81 | `/stream` | MJPEG 实时流（与抓图共用摄像头互斥锁，抓图时让路） |

> 抓图与推流分端口运行，香橙派调用 `:80/capture` 不会被 `:81/stream` 阻塞。

## 与香橙派链路的关系

ESP32-S3-CAM 上电联网后，由香橙派 AIpro 侧脚本（见 `../hand_demo/`）定时请求 `http://<板子IP>/capture` 拉取 JPEG，送入昇腾 NPU 上的 YOLOv8 模型推理。