---
name: 工程任务 / 功能迭代
about: 规划机械臂控制、夹爪标定、视觉部署或云端平台的新功能与实验任务
title: "[Task] "
labels: ["enhancement"]
---

## 目标背景
<!-- 说明要解决什么问题或达成什么阶段指标 -->

## 涉及模块
- [ ] `firmware/arm-ctrl`（STM32F405 主控）
- [ ] `firmware/motor-driver`（STM32F103 驱动板）
- [ ] `cloud/onenet_demo`（云端中控台 / OneNET MQTT / 边缘桥接）
- [ ] `vision/`（ESP32-S3-CAM / 昇腾 NPU / 标定与复检）
- [ ] `sim/`（PyBullet 1:1 仿真）

## 任务拆解
- [ ] ...
- [ ] ...

## 验收标准
<!-- 明确可量化的测试条件或实机现象 -->

## 安全与脱敏检查
- [ ] 涉及驱动板烧录时禁用了 `-e all` 并已完成 128 KB 备份
- [ ] 机械拆装/手动零点操作在断电或 `!STOP` 断力下进行
- [ ] 文档与代码不包含真实 IP、密钥、AccessKey、密码或个人信息
