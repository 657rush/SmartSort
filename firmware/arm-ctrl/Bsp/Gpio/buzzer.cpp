/**
 * @file buzzer.cpp
 * @brief 蜂鸣器驱动实现
 *
 * 硬件原理：
 *   - PB14输出PWM -> NMOS栅极
 *   - PWM高电平 -> NMOS导通 -> 蜂鸣器与3.3V形成回路 -> 蜂鸣器响
 *   - PWM低电平 -> NMOS截止 -> 回路断开 -> 蜂鸣器停
 *
 * TIM12时钟：APB1总线，84MHz
 * PWM频率计算：Freq = 84000000 / (Prescaler + 1) / (Period + 1)
 * 例如 2kHz: PSC=83, ARR=499 -> 84MHz/84/500 = 2000Hz
 * 例如 4kHz: PSC=83, ARR=249 -> 84MHz/84/250 = 4000Hz
 * 例如 1kHz: PSC=83, ARR=999 -> 84MHz/84/1000 = 1000Hz
 */

#include "buzzer.hpp"
#include "cmsis_os.h"

/* 外部定时器句柄（由CubeMX生成，在tim.c中定义） */
extern TIM_HandleTypeDef htim12;

/**
 * @brief 构造函数
 *
 * 配置TIM12_CH1为PWM输出，设置蜂鸣器频率。
 *
 * @param _freq 蜂鸣器PWM频率（Hz），默认2000
 */
Buzzer::Buzzer(uint32_t _freq)
    : running_(false)
{
    // 频率钳位：1kHz ~ 4kHz
    if (_freq < 1000) _freq = 1000;
    else if (_freq > 4000) _freq = 4000;
    freq_ = _freq;

    TIM_OC_InitTypeDef sConfigOC = {0};

    // TIM12时钟已在CubeMX的HAL_TIM_Base_MspInit中使能
    // 此处重新配置TIM12的频率
    htim12.Instance = TIM12;
    htim12.Init.Prescaler = 83;                                    // 分频：84MHz/84 = 1MHz
    htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim12.Init.Period = 1000000 / freq_ - 1;                     // 自动重载：1MHz/freq
    htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
    {
        Error_Handler();
    }

    // 配置PWM模式1，极性为HIGH
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;                      // 初始占空比0（关闭）
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    // GPIO复用功能已在tim.c的HAL_TIM_MspPostInit中配置为PB14/TIM12_CH1
}

/**
 * @brief 启动蜂鸣器（持续响）
 *
 * 以100%占空比输出PWM，蜂鸣器持续发声。
 * 调用On()后会一直响，直到调用Off()。
 */
void Buzzer::On(void)
{
    // 确保通道已启动（幂等操作）
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
    // 100%占空比 -> 持续高电平 -> NMOS导通 -> 蜂鸣器响
    htim12.Instance->CCR1 = htim12.Init.Period;
    running_ = true;
}

/**
 * @brief 关闭蜂鸣器
 *
 * 停止PWM输出，蜂鸣器静音。
 */
void Buzzer::Off(void)
{
    // 0%占空比 -> 低电平 -> NMOS截止 -> 蜂鸣器停
    htim12.Instance->CCR1 = 0;
    running_ = false;
}

/**
 * @brief 蜂鸣一次（阻塞延时）
 *
 * @param _durationMs 蜂鸣持续时间（毫秒）
 * @param _freqHz 蜂鸣频率（Hz），0表示使用默认频率
 */
void Buzzer::Beep(uint32_t _durationMs, uint32_t _freqHz)
{
    if (_freqHz != 0 && _freqHz != freq_)
    {
        SetFreq(_freqHz);
    }

    On();
    osDelay(_durationMs);
    Off();
}

/**
 * @brief 设置蜂鸣器频率
 *
 * 重新配置TIM12的PWM频率。
 * 注意：此函数会重置TIM12_CH1的占空比为0。
 *
 * @param _freqHz 频率（Hz），范围1000~4000
 */
void Buzzer::SetFreq(uint32_t _freqHz)
{
    if (_freqHz < 1000) _freqHz = 1000;
    else if (_freqHz > 4000) _freqHz = 4000;
    freq_ = _freqHz;

    // 停止定时器
    HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_1);

    // 重新配置频率
    htim12.Init.Period = 1000000 / freq_ - 1;
    htim12.Instance->ARR = htim12.Init.Period;

    // 清零计数器
    htim12.Instance->CNT = 0;

    running_ = false;
}

/**
 * @brief 蜂鸣器是否正在响
 * @return true 表示正在响，false 表示已关闭
 */
bool Buzzer::IsOn(void) const
{
    return running_;
}
