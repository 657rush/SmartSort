/**
 * @file analog.cpp
 * @brief 模拟量采集驱动实现
 *
 * 通过调用底层ADC驱动函数（AdcGetChipTemperature, AdcGetVoltage, AdcGetRaw）
 * 实现模拟量采集功能。
 */

#include "analog.hpp"

/**
 * @brief 获取芯片内部温度
 *
 * 通过ADC读取STM32内部温度传感器通道的值，转换为摄氏度。
 *
 * @return 芯片温度，单位摄氏度
 */
float Analog::GetChipTemperature()
{
    return AdcGetChipTemperature();
}

/**
 * @brief 获取指定ADC通道的电压值
 *
 * 将枚举通道号映射为底层ADC通道号，通过AdcGetVoltage读取电压。
 *
 * @param _channel 逻辑通道编号
 * @return 电压值，单位伏特
 */
float Analog::GetVoltage(Analog::AdcChannel_t _channel)
{
    switch (_channel)
    {
        case CH1:
            return AdcGetVoltage(ADC_CH1);
        case CH2:
            return AdcGetVoltage(ADC_CH2);
        case CH3:
            return AdcGetVoltage(ADC_CH3);
        case CH4:
            return AdcGetVoltage(ADC_CH4);
    }

    return 0;
}

/**
 * @brief 获取指定ADC通道的原始ADC值
 *
 * 将枚举通道号映射为底层ADC通道号，通过AdcGetRaw读取原始值。
 *
 * @param _channel 逻辑通道编号
 * @return 原始ADC转换值（12位：0~4095）
 */
uint16_t Analog::GetRaw(Analog::AdcChannel_t _channel)
{
    switch (_channel)
    {
        case CH1:
            return AdcGetRaw(ADC_CH1);
        case CH2:
            return AdcGetRaw(ADC_CH2);
        case CH3:
            return AdcGetRaw(ADC_CH3);
        case CH4:
            return AdcGetRaw(ADC_CH4);
    }

    return 0;
}
