/**
  ******************************************************************************
  * @file    tb67h450_base.h
  * @brief   TB67H450驱动器基类头文件
  * @details TB67H450是一款两相步进电机驱动器，支持FOC正弦波驱动
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_TB67H450_BASE_H
#define STEPPER_MOTOR_DRIVER_TB67H450_BASE_H

#include "driver_base.h"

/**
  * @class TB67H450Base
  * @brief TB67H450驱动器基类
  * @details 实现FOC矢量控制和驱动器接口
  *
  * TB67H450特点：
  * - 两相步进电机驱动器
  * - 支持FOC正弦波驱动
  * - 最大电流3.3A
  * - 内置1/32细分控制器
  *
  * 硬件连接：
  * - A相线圈：OUTA+、OUTA-
  * - B相线圈：OUTB+、OUTB-
  * - DAC参考电压：VREF
  * - 电流采样电阻：0.1Ω（产生VREF电压）
  */
class TB67H450Base : public DriverBase
{
public:
    /** @brief 默认构造函数 */
    explicit TB67H450Base()
    = default;

    /**
     * @brief 初始化驱动器
     * @details 调用GPIO和PWM初始化
     */
    void Init() override;

    /**
     * @brief 设置FOC电流矢量
     * @param _directionInCount 电角度方向（0~1023）
     * @param _current_mA 目标电流（0~3300mA）
     *
     * FOC计算流程：
     * 1. 根据方向计算A/B相的正弦值
     * 2. 将电流值转换为DAC值
     * 3. 计算两相的实际驱动电压
     * 4. 根据正弦值符号设置IN引脚方向
     */
    void SetFocCurrentVector(uint32_t _directionInCount, int32_t _current_mA) override;

    /**
     * @brief 进入休眠模式
     * @details 关闭DAC输出，设置IN引脚为低以停止输出
     */
    void Sleep() override;

    /**
     * @brief 刹车模式
     * @details 关闭DAC输出，短路两相线圈实现快速制动
     */
    void Brake() override;


protected:
    /**
     * @brief 设置两相线圈电流
     * @param _currentA_3300mAIn12Bits A相电流值（12位DAC，0~3300mA）
     * @param _currentB_3300mAIn12Bits B相电流值（12位DAC，0~3300mA）
     * @details 通过DAC输出对应电压到驱动器
     */
    void SetTwoCoilsCurrent(uint16_t _currentA_3300mAIn12Bits, uint16_t _currentB_3300mAIn12Bits) override;

    // ========== 平台相关虚函数（子类实现） ==========

    /**
     * @brief 初始化GPIO
     * @details 初始化控制IN引脚和使能引脚
     */
    virtual void InitGpio() {};

    /**
     * @brief 初始化PWM
     * @details 初始化DAC输出PWM
     */
    virtual void InitPwm(){};

    /**
     * @brief DAC输出电压
     * @param _voltageA_3300mVIn12bits A相电压（12位，0~3300mV）
     * @param _voltageB_3300mVIn12bits B相电压（12位，0~3300mV）
     * @details 通过PWM/DAC输出对应电压
     */
    virtual void DacOutputVoltage(uint16_t _voltageA_3300mVIn12bits, uint16_t _voltageB_3300mVIn12bits){};

    /**
     * @brief 设置A相输入
     * @param _statusAp A+引脚状态
     * @param _statusAm A-引脚状态
     * @details 控制A相线圈的电流方向
     */
    virtual void SetInputA(bool _statusAp, bool _statusAm){};

    /**
     * @brief 设置B相输入
     * @param _statusBp B+引脚状态
     * @param _statusBm B-引脚状态
     * @details 控制B相线圈的电流方向
     */
    virtual void SetInputB(bool _statusBp, bool _statusBm){};
};

#endif //STEPPER_MOTOR_DRIVER_TB67H450_BASE_H