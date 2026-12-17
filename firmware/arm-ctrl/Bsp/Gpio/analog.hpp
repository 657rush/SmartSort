/**
 * @file analog.hpp
 * @brief 模拟量采集驱动 - ADC电压读取和芯片温度测量
 *
 * 通过STM32 ADC外设读取模拟电压值，支持4路ADC通道。
 */

#ifndef REF_STM32F4_ANALOG_H
#define REF_STM32F4_ANALOG_H

#include <cstdint>
#include <adc.h>

/**
 * @brief 模拟量采集类
 *
 * 封装ADC操作，提供电压值读取、原始ADC值读取和芯片温度测量功能。
 */
class Analog
{
private:

public:
    /** @brief ADC通道选择枚举 */
    enum AdcChannel_t
    {
        CH1,    /**< ADC通道1 */
        CH2,    /**< ADC通道2 */
        CH3,    /**< ADC通道3 */
        CH4     /**< ADC通道4 */
    };

    Analog()
    = default;

    /**
     * @brief 获取芯片内部温度
     * @return 芯片温度，单位摄氏度
     */
    float GetChipTemperature();

    /**
     * @brief 获取指定ADC通道的电压值
     * @param _channel ADC通道编号
     * @return 电压值，单位伏特
     */
    float GetVoltage(AdcChannel_t _channel);

    /**
     * @brief 获取指定ADC通道的原始ADC值
     * @param _channel ADC通道编号
     * @return 原始ADC转换值（12位分辨率：0~4095）
     */
    uint16_t GetRaw(AdcChannel_t _channel);
};

#endif //REF_STM32F4_ANALOG_H
