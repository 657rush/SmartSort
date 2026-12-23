/**
  ******************************************************************************
  * @file    encoder_base.h
  * @brief   编码器基类头文件
  * @details 定义编码器抽象接口，提供角度读取和校准功能
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_ENCODER_BASE_H
#define STEPPER_MOTOR_DRIVER_ENCODER_BASE_H

#include <cstdint>

/**
  * @brief 角度数据结构
  * @details 存储编码器的原始角度和校准后角度
  */
typedef struct
{
    uint16_t rawAngle;          /**< 原始角度（未经校准） */
    uint16_t rectifiedAngle;    /**< 校准后的角度值 */
    bool rectifyValid;          /**< 校准数据是否有效 */
} AngleData_t;

/**
  * @class EncoderBase
  * @brief 编码器基类
  * @details 定义编码器公共接口，所有具体编码器实现需继承此类
  *
  * 主要功能：
  * - 读取原始角度数据
  * - 提供校准后角度
  * - 校验校准数据有效性
  *
  * 分辨率说明：
  * - MT6816传感器分辨率为14位 = 16384 = 2^14
  * - 每个角度状态用一个uint16_t存储
  * - 校准需要32KB Flash存储（16384 * 2字节）
  */
class EncoderBase
{
public:
    /** @brief 角度数据（包含原始和校准后角度） */
    AngleData_t angleData{0};

    /**
      * @brief 编码器分辨率
      * @details MT6816为14位分辨率，即16384个状态
      *          用于角度值的范围映射和校验
      */
    const int32_t RESOLUTION = ((int32_t) ((0x00000001U) << 14));

    /**
     * @brief 初始化编码器
     * @return 初始化是否成功
     */
    virtual bool Init() = 0;

    /**
     * @brief 更新角度值
     * @return 校准后的角度值
     * @details 通过SPI读取编码器原始角度，转换为校准后角度
     */
    virtual uint16_t UpdateAngle() = 0;

    /**
     * @brief 检查是否已校准
     * @return true=已校准，false=未校准
     */
    virtual bool IsCalibrated() = 0;
};

#endif //STEPPER_MOTOR_DRIVER_ENCODER_BASE_H