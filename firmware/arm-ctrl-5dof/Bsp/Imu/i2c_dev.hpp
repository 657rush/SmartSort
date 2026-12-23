/**
 * @file i2c_dev.hpp
 * @brief I2C设备通信库（移植自Arduino I2Cdev库至STM32 HAL）
 *
 * 提供I2C设备底层读写封装，支持按位、按字节、按字的读写操作。
 * 基于STM32 HAL库的I2C驱动，适用于MPU6050等I2C传感器。
 *
 * 主要功能：
 * - 单bit/多bits读写（用于访问寄存器中的位域）
 * - 单字节/双字节读写
 * - 多字节/多字连续读写
 * - 可配置超时时间
 */

#ifndef _I2CDEV_H_
#define _I2CDEV_H_

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "stm32f4xx_hal.h"
#include "i2c.h"

#define true 1
#define false 0

/** 默认I2C读取超时时间（毫秒） */
#define I2CDEV_DEFAULT_READ_TIMEOUT     1000

/** 初始化I2Cdev库，保存I2C句柄
 *  @param hi2c STM32 HAL I2C句柄指针
 */
void I2Cdev_init(I2C_HandleTypeDef *hi2c);

// ======================== I2C 读取函数 ========================

/** 读取寄存器中指定bit的值
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitNum 位编号(0-7)
 *  @param[out] data 读取到的数据（0或1）
 *  @param timeout 超时时间(ms)，默认1000
 *  @return 操作状态
 */
uint8_t I2Cdev_readBit(uint8_t devAddr, uint8_t regAddr, uint8_t bitNum, uint8_t *data,
                       uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 读取寄存器中指定bit的值（16位数据版本）
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitNum 位编号(0-15)
 *  @param[out] data 读取到的数据（0或1）
 *  @param timeout 超时时间(ms)
 *  @return 操作状态
 */
uint8_t I2Cdev_readBitW(uint8_t devAddr, uint8_t regAddr, uint8_t bitNum, uint16_t *data,
                        uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 读取寄存器中连续多个bit的值
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitStart 起始位编号
 *  @param length 位域长度
 *  @param[out] data 读取到的数据
 *  @param timeout 超时时间(ms)
 *  @return 操作状态
 */
uint8_t
I2Cdev_readBits(uint8_t devAddr, uint8_t regAddr, uint8_t bitStart, uint8_t length, uint8_t *data,
                uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 读取寄存器中连续多个bit的值（16位数据版本）
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitStart 起始位编号
 *  @param length 位域长度
 *  @param[out] data 读取到的数据
 *  @param timeout 超时时间(ms)
 *  @return 操作状态
 */
uint8_t
I2Cdev_readBitsW(uint8_t devAddr, uint8_t regAddr, uint8_t bitStart, uint8_t length, uint16_t *data,
                 uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 读取寄存器的一个字节
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param[out] data 读取到的字节数据
 *  @param timeout 超时时间(ms)
 *  @return 操作状态
 */
uint8_t
I2Cdev_readByte(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 读取寄存器的两个字节（16位字，大端序）
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param[out] data 读取到的16位数据
 *  @param timeout 超时时间(ms)
 *  @return 操作状态
 */
uint8_t
I2Cdev_readWord(uint8_t devAddr, uint8_t regAddr, uint16_t *data, uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 连续读取多个字节
 *  @param devAddr I2C设备地址
 *  @param regAddr 起始寄存器地址
 *  @param length 读取字节数
 *  @param[out] data 读取到的数据缓冲区
 *  @param timeout 超时时间(ms)
 *  @return 实际读取的字节数
 */
uint8_t I2Cdev_readBytes(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data,
                         uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

/** 连续读取多个16位字
 *  @param devAddr I2C设备地址
 *  @param regAddr 起始寄存器地址
 *  @param length 读取字数
 *  @param[out] data 读取到的数据缓冲区
 *  @param timeout 超时时间(ms)
 *  @return 实际读取的字数
 */
uint8_t I2Cdev_readWords(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint16_t *data,
                         uint16_t timeout = I2CDEV_DEFAULT_READ_TIMEOUT);

// ======================== I2C 写入函数 ========================

/** 写入寄存器中指定bit的值
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitNum 位编号(0-7)
 *  @param data 要写入的值（0或1）
 *  @return 操作状态
 */
uint16_t I2Cdev_writeBit(uint8_t devAddr, uint8_t regAddr, uint8_t bitNum, uint8_t data);

/** 写入寄存器中指定bit的值（16位数据版本）
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitNum 位编号(0-15)
 *  @param data 要写入的值（0或1）
 *  @return 操作状态
 */
uint16_t I2Cdev_writeBitW(uint8_t devAddr, uint8_t regAddr, uint8_t bitNum, uint16_t data);

/** 写入寄存器中连续多个bit的值
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitStart 起始位编号
 *  @param length 位域长度
 *  @param data 要写入的值
 *  @return 操作状态
 */
uint16_t I2Cdev_writeBits(uint8_t devAddr, uint8_t regAddr, uint8_t bitStart, uint8_t length, uint8_t data);

/** 写入寄存器中连续多个bit的值（16位数据版本）
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param bitStart 起始位编号
 *  @param length 位域长度
 *  @param data 要写入的值
 *  @return 操作状态
 */
uint16_t I2Cdev_writeBitsW(uint8_t devAddr, uint8_t regAddr, uint8_t bitStart, uint8_t length, uint16_t data);

/** 写入一个字节到寄存器
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param data 要写入的字节数据
 *  @return 操作状态
 */
uint16_t I2Cdev_writeByte(uint8_t devAddr, uint8_t regAddr, uint8_t data);

/** 写入两个字节到寄存器（16位字，大端序）
 *  @param devAddr I2C设备地址
 *  @param regAddr 寄存器地址
 *  @param data 要写入的16位数据
 *  @return 操作状态
 */
uint16_t I2Cdev_writeWord(uint8_t devAddr, uint8_t regAddr, uint16_t data);

/** 连续写入多个字节
 *  @param devAddr I2C设备地址
 *  @param regAddr 起始寄存器地址
 *  @param length 写入字节数
 *  @param data 要写入的数据缓冲区
 *  @return 操作状态
 */
uint16_t I2Cdev_writeBytes(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data);

/** 连续写入多个16位字
 *  @param devAddr I2C设备地址
 *  @param regAddr 起始寄存器地址
 *  @param length 写入字数
 *  @param data 要写入的数据缓冲区
 *  @return 操作状态
 */
uint16_t I2Cdev_writeWords(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint16_t *data);

#endif /* _I2CDEV_H_ */

