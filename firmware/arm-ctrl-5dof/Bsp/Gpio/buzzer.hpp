/**
 * @file buzzer.hpp
 * @brief 蜂鸣器驱动 - 独立使用TIM12_CH1（PWM）控制无源蜂鸣器
 *
 * 硬件连接：
 *   - 蜂鸣器一端接3.3V，另一端接NMOS漏极
 *   - NMOS栅极由PB14（TIM12_CH1）控制
 *   - PB14高电平 -> NMOS导通 -> 蜂鸣器响
 *   - PB14低电平 -> NMOS截止 -> 蜂鸣器停
 *
 * PWM参数：
 *   - 频率范围：1kHz ~ 4kHz（常见2kHz/4kHz）
 *   - 占空比固定100%（持续高电平驱动蜂鸣器）
 */

#ifndef REF_STM32F4_BUZZER_H
#define REF_STM32F4_BUZZER_H

#include <cstdint>
#include <tim.h>

/**
 * @brief 蜂鸣器控制类
 *
 * 通过TIM12_CH1（PWM::CH_B1）输出PWM信号控制无源蜂鸣器。
 * 提供开关和蜂鸣接口，支持不同频率和持续时间的蜂鸣。
 */
class Buzzer
{
private:
    uint32_t freq_;   /**< 蜂鸣器PWM频率（Hz），默认2000 */
    bool running_;    /**< 当前是否正在响 */

public:
    /**
     * @brief 构造函数
     * @param _freq 蜂鸣器频率（Hz），范围1000~4000，默认2000
     */
    explicit Buzzer(uint32_t _freq = 2000);

    /**
     * @brief 启动蜂鸣器（持续响）
     *
     * 以固定100%占空比输出PWM，蜂鸣器持续发声。
     * 调用On()后会一直响，直到调用Off()。
     */
    void On(void);

    /**
     * @brief 关闭蜂鸣器
     *
     * 停止PWM输出，蜂鸣器静音。
     */
    void Off(void);

    /**
     * @brief 蜂鸣一次
     *
     * 在调用点通过阻塞延时实现单次蜂鸣。
     * 蜂鸣期间保持发声，延时结束后自动停止。
     *
     * @param _durationMs 蜂鸣持续时间（毫秒）
     * @param _freqHz 蜂鸣频率（Hz），覆盖默认频率，默认0表示使用构造时的freq_
     * @note 此函数会阻塞当前任务/线程
     */
    void Beep(uint32_t _durationMs, uint32_t _freqHz = 0);

    /**
     * @brief 设置蜂鸣器频率
     *
     * 重新配置TIM12的PWM频率。
     * 注意：改变频率会影响TIM12上的所有通道。
     *
     * @param _freqHz 频率（Hz），范围1000~4000
     */
    void SetFreq(uint32_t _freqHz);

    /**
     * @brief 蜂鸣器是否正在响
     * @return true 表示正在响（占空比为100%），false 表示已关闭
     */
    bool IsOn(void) const;
};

#endif //REF_STM32F4_BUZZER_H
