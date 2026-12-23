# Port/Memory - EEPROM 模拟模块

## 概述

本模块实现了基于 STM32 Flash 的 EEPROM 模拟功能，为嵌入式系统提供非易失性数据存储能力。

由于 STM32F103CBT6 没有内置硬件 EEPROM，本模块使用 Flash 存储区模拟 EEPROM 功能，通过软件缓冲机制实现字节级读写操作。

---

## 目录结构

```
Port/Memory/
├── eeprom_interface.h     # EEPROM 高层接口类（C++）
├── emulated_eeprom.h      # 模拟 EEPROM 底层接口（C）
└── emulated_eeprom.cpp    # 模拟 EEPROM 实现代码
```

---

## 文件说明

### 1. eeprom_interface.h

提供面向对象的 EEPROM 操作接口，支持：
- 字节级读写
- 任意类型对象的序列化存储
- 缓冲机制与延迟提交
- 数据有效性检查

### 2. emulated_eeprom.h

定义底层 C 语言接口：
- 直接读写函数
- 缓冲读写函数
- 缓冲区刷新函数
- 支持多种 STM32 系列芯片

### 3. emulated_eeprom.cpp

实现核心功能：
- Flash 扇区擦除与编程
- RAM 缓冲区管理
- 跨平台兼容（支持 F0/F1/F2/F3/F4/F7/L0/L1/L4/G0/G4/H7/WB/MP1）

---

## 核心功能

### 1. 模拟 EEPROM 原理

| 特性 | 说明 |
|------|------|
| **存储介质** | STM32 Flash 最后一页（默认 1KB） |
| **地址范围** | 0 ~ E2END（默认 0 ~ 1023） |
| **擦除方式** | 按页擦除（STM32F1: 1KB/页） |
| **寿命优化** | 缓冲区机制减少 Flash 擦写次数 |

### 2. 缓冲机制

```
┌─────────────────────────────────────────────────────────────┐
│                    数据写入流程                              │
├─────────────────────────────────────────────────────────────┤
│  用户写入 → RAM缓冲区 → [延迟] → Flash编程                   │
│                   │                                         │
│                   ↓                                         │
│           commit() / commitASAP=true                        │
└─────────────────────────────────────────────────────────────┘
```

**优势**：
- 多次小数据写入合并为一次 Flash 操作
- 减少 Flash 擦写次数，延长芯片寿命
- 提高写入性能

---

## 使用方法

### 基本用法（C++）

```cpp
#include "eeprom_interface.h"

// 创建 EEPROM 实例
EEPROM eeprom;

// 写入单个字节
eeprom.write(0x00, 0x55);

// 读取单个字节
uint8_t value = eeprom.read(0x00);

// 写入结构体
struct Config {
    uint16_t speed;
    uint8_t acceleration;
    bool enabled;
} config = {1000, 50, true};

eeprom.put(0x10, config);

// 读取结构体
Config saved_config;
eeprom.get(0x10, saved_config);

// 手动提交（当 commitASAP=false 时）
eeprom.setCommitASAP(false);
eeprom.write(0x20, 0xAA);
eeprom.commit();  // 手动刷新到 Flash
```

### C 语言接口

```c
#include "emulated_eeprom.h"

// 直接读写（自动刷新）
eeprom_write_byte(0x00, 0x55);
uint8_t value = eeprom_read_byte(0x00);

// 缓冲读写（需手动刷新）
eeprom_buffer_fill();                    // 加载 Flash 到缓冲区
eeprom_buffered_write_byte(0x01, 0xAA);  // 写入缓冲区
eeprom_buffer_flush();                   // 刷新到 Flash
uint8_t buf_value = eeprom_buffered_read_byte(0x01);
```

---

## 配置参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `FLASH_PAGE_SIZE` | 1024 | 模拟 EEPROM 大小（字节） |
| `E2END` | 1023 | 最大地址（FLASH_PAGE_SIZE - 1） |
| `FLASH_BASE_ADDRESS` | Flash 最后一页 | EEPROM 存储起始地址 |

---

## 技术细节

### Flash 地址计算

```c
// 默认使用 Flash 最后一页
#define FLASH_BASE_ADDRESS ((uint32_t)((FLASH_END + 1) - FLASH_PAGE_SIZE))

// STM32F103CBT6 (128KB Flash)
// FLASH_END = 0x0801FFFF
// FLASH_BASE_ADDRESS = 0x0801F800 (最后 1KB)
```

### 跨平台兼容

支持的 STM32 系列：
- F0, F1, F2, F3, F4, F7
- L0, L1, L4, L5
- G0, G4
- H7, WB, MP1

---

## 注意事项

1. **Flash 寿命**：Flash 擦写次数有限（通常 10000 次），避免频繁写入
2. **数据完整性**：刷新过程中掉电可能导致数据丢失
3. **地址范围**：不要超出 E2END 范围
4. **缓冲区大小**：默认 1KB，占用 RAM 空间

---

## 典型应用场景

| 场景 | 说明 |
|------|------|
| **配置存储** | 电机参数、用户设置 |
| **数据记录** | 运行时状态、故障日志 |
| **校准数据** | 传感器校准系数 |
| **状态保存** | 断电前状态保存 |

---

## 设计优势

| 特性 | 优势 |
|------|------|
| **硬件抽象** | 统一接口，底层实现透明 |
| **平台兼容** | 支持多种 STM32 系列 |
| **寿命优化** | 缓冲机制减少擦写 |
| **类型安全** | C++ 模板支持任意类型 |
| **易于使用** | 类 Arduino EEPROM API |