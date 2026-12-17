/**
 * @file pwm.hpp
 * @brief PWM输出驱动 - 通过TIM9和TIM12产生四路PWM信号
 *
 * 用于机器人手臂的舵机/电机控制：
 *   - TIM9通道1/2（CH_A1/CH_A2）：频率可配置PWM输出
 *   - TIM12通道1/2（CH_B1/CH_B2）：频率可配置PWM输出
 */

#ifndef REF_STM32F4_PWM_H
#define REF_STM32F4_PWM_H

#include <cstdint>
#include <tim.h>

/**
 * @brief PWM输出控制类
 *
 * 封装TIM9和TIM12两路定时器，提供四路独立PWM通道。
 * 频率范围：10Hz ~ 84kHz，占空比精度：0.1%（1000级）。
 */
class PWM
{
private:

public:
    /** @brief PWM通道选择枚举 */
    enum PwmChannel_t
    {
        CH_ALL,     /**< 全部通道 */
        CH_A1,      /**< TIM9通道1 */
        CH_A2,      /**< TIM9通道2 */
        CH_B1,      /**< TIM12通道1 */
        CH_B2       /**< TIM12通道2 */
    };

    /**
     * @brief 构造函数，初始化PWM定时器
     * @param _freqHzA TIM9的PWM频率（Hz），范围10~84000，默认21000
     * @param _freqHzB TIM12的PWM频率（Hz），范围10~84000，默认21000
     */
    explicit PWM(uint32_t _freqHzA = 21000, uint32_t _freqHzB = 21000);

    /**
     * @brief 启动指定通道的PWM输出
     * @param _channel 要启动的PWM通道，默认为CH_ALL（全部启动）
     */
    void Start(PwmChannel_t _channel = CH_ALL);

    /**
     * @brief 设置指定通道的PWM占空比
     * @param _channel 要设置的PWM通道，默认为CH_ALL
     * @param _duty 占空比 (0.0 ~ 1.0)，0表示0%，1表示100%
     */
    void SetDuty(PwmChannel_t _channel = CH_ALL, float _duty = 0);

};

#endif //REF_STM32F4_PWM_H
