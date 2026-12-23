/**
  ******************************************************************************
  * @file    mt6816_base.h
  * @brief   MT6816磁编码器基类头文件
  * @details MT6816是一款14位磁编码器，通过SPI通信读取角度数据
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_MT6816_BASE_H
#define STEPPER_MOTOR_DRIVER_MT6816_BASE_H

#include <cstdint>
#include "encoder_base.h"

/**
  * @brief SPI原始数据结构
  * @details 存储MT6816通过SPI读取的原始数据
  */
typedef struct
{
    uint16_t rawData;       /**< SPI原始16位数据 */
    uint16_t rawAngle;      /**< 14位原始角度（从rawData提取） */
    bool noMagFlag;         /**< 无磁铁标志（bit1） */
    bool checksumFlag;      /**< 校验标志（奇偶校验） */
} SpiRawData_t;

/**
  * @class MT6816Base
  * @brief MT6816磁编码器基类
  * @details 实现MT6816传感器的SPI通信和角度读取
  *
  * MT6816特点：
  * - 14位分辨率（16384个状态）
  * - SPI通信接口
  * - 奇偶校验功能
  * - 无磁铁检测
  *
  * 通信协议：
  * - 16位SPI传输
  * - 命令格式：0x80 | 寄存器地址
  * - 寄存器：
  *   - 0x03：角度低8位
  *   - 0x04：角度高6位 + 状态位
  */
class MT6816Base : public EncoderBase
{
public:
    /**
     * @brief 构造函数
     * @param _quickCaliDataPtr 快速校准数据指针（校准查找表）
     *
     * 校准数据说明：
     * - 大小：16384个uint16_t（32KB Flash）
     * - 作用：将原始角度映射到校准后角度
     * - 初始化：检查是否全为0xFFFF判断有效性
     */
    explicit MT6816Base(uint16_t* _quickCaliDataPtr) :
            quickCaliDataPtr(_quickCaliDataPtr),
            spiRawData(SpiRawData_t{0})
    {
    }

    /**
     * @brief 初始化编码器
     * @return 校准数据是否有效
     */
    bool Init() override;

    /**
     * @brief 更新角度值
     * @return 校准后的角度值
     * @details 通过SPI读取原始角度，经过校验后转换为校准后角度
     */
    uint16_t UpdateAngle() override;

    /**
     * @brief 检查是否已校准
     * @return true=已校准，false=未校准
     */
    bool IsCalibrated() override;

private:
    /** @brief SPI原始数据 */
    SpiRawData_t spiRawData;

    /** @brief 快速校准数据指针（查找表） */
    uint16_t* quickCaliDataPtr;

    /** @brief SPI发送数据缓冲 */
    uint16_t dataTx[2];

    /** @brief SPI接收数据缓冲 */
    uint16_t dataRx[2];

    /** @brief 校验计数（用于奇偶校验） */
    uint8_t hCount;

    // ========== 平台相关虚函数（子类实现） ==========

    /**
     * @brief 初始化SPI
     * @details 初始化SPI硬件接口
     */
    virtual void SpiInit() = 0;

    /**
     * @brief SPI传输并读取16位数据
     * @param _dataTx 发送的16位数据
     * @return 接收的16位数据
     * @details 单次SPI传输操作
     */
    virtual uint16_t SpiTransmitAndRead16Bits(uint16_t _dataTx) = 0;
};

#endif //STEPPER_MOTOR_DRIVER_MT6816_BASE_H