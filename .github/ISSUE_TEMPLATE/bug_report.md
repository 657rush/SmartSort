---
name: 故障报告 (Bug Report)
about: 反馈机械臂主控、驱动板 CAN、边缘桥接或云端网页的实机异常与 Bug
title: "[Bug] "
labels: ["bug"]
---

## 现象描述
<!-- 请简要描述发生的问题、触发频率（偶发 / 必现）以及影响范围 -->

## 发生环境
- 涉及模块：`arm-ctrl` / `motor-driver` / `cloud/onenet_demo` / `vision` / `sim`
- 固件 / 代码提交：`git rev-parse --short HEAD`
- 机械臂状态：上电未使能 / 已 `!START` / 运动中

## 诊断回包（涉及硬件请尽可能附上）
```text
#STATUS
（粘贴完整回包）

#CAN_STAT
（粘贴完整回包）
```

## 复现步骤
1. ...
2. ...
3. ...

## 安全提醒
- [ ] 提交前已检查不包含任何真实 IP、密钥、AccessKey、密码或个人信息
