/**
 * @file pwm.cpp
 * @brief PWM输出驱动实现
 *
 * 定时器配置：
 *   - TIM9：APB2总线，168MHz时钟，用于CH_A1/CH_A2
 *   - TIM12：APB1总线，84MHz时钟，用于CH_B1/CH_B2
 * 占空比精度：1000级（Period=999），即0.1%精度。
 */

#include "pwm.hpp"

/**
 * @brief 构造函数，初始化两路PWM定时器
 *
 * 配置TIM9和TIM12为PWM模式1输出。
 * 预分频器计算：Prescaler = 时钟频率 / 目标频率 - 1
 * 注意：TIM9在APB2上（168MHz），TIM12在APB1上（84MHz）
 *
 * @param _freqHzA TIM9的PWM频率，范围10~84000Hz，超出范围会钳位
 * @param _freqHzB TIM12的PWM频率，范围10~84000Hz，超出范围会钳位
 */
PWM::PWM(uint32_t _freqHzA, uint32_t _freqHzB)
{
    // 频率钳位：TIM9在APB2上，时钟168MHz
    if (_freqHzA > 84000)_freqHzA = 84000;
    else if (_freqHzA < 10)_freqHzA = 10;

    // 频率钳位：TIM12在APB1上，时钟84MHz
    if (_freqHzB > 84000)_freqHzB = 84000;
    else if (_freqHzB < 10)_freqHzB = 10;


    TIM_OC_InitTypeDef sConfigOC = {0};

    // ====== TIM9配置（APB2，168MHz，CH_A1/CH_A2）======
    htim9.Instance = TIM9;
    htim9.Init.Prescaler = 168000 / _freqHzA - 1;  // 预分频器：使TIM9计数频率 = 目标频率 * 1000
    htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim9.Init.Period = 999;                        // 1000级占空比精度
    htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim9) != HAL_OK)
    {
        Error_Handler();
    }
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim9);

    // ====== TIM12配置（APB1，84MHz，CH_B1/CH_B2）======
    htim12.Instance = TIM12;
    htim12.Init.Prescaler = 84000 / _freqHzB - 1;   // 预分频器：使TIM12计数频率 = 目标频率 * 1000
    htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim12.Init.Period = 999;                        // 1000级占空比精度
    htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
    {
        Error_Handler();
    }
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim12);

}

/**
 * @brief 启动指定通道的PWM输出
 *
 * 启动前先将CCR清零，确保输出从低电平开始。
 *
 * @param _channel 要启动的PWM通道
 */
void PWM::Start(PWM::PwmChannel_t _channel)
{
    switch (_channel)
    {
        case CH_A1:
            TIM9->CCR1 = 0;
            HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
            break;
        case CH_A2:
            TIM9->CCR2 = 0;
            HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);
            break;
        case CH_B1:
            TIM12->CCR1 = 0;
            HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
            break;
        case CH_B2:
            TIM12->CCR2 = 0;
            HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
            break;
        case CH_ALL:
            // 启动全部四路PWM
            TIM9->CCR1 = 0;
            HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
            TIM9->CCR2 = 0;
            HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);
            TIM12->CCR1 = 0;
            HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
            TIM12->CCR2 = 0;
            HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
            break;
    }
}

/**
 * @brief 设置指定通道的PWM占空比
 *
 * 将0~1的占空比映射为0~1000的CCR值（Period=999，所以CCR=1000时仍为100%占空比）。
 *
 * @param _channel 要设置的PWM通道
 * @param _duty 占空比 (0.0 ~ 1.0)，超出范围自动钳位
 */
void PWM::SetDuty(PWM::PwmChannel_t _channel, float _duty)
{
    // 占空比钳位
    if (_duty > 1)_duty = 1;
    else if (_duty < 0)_duty = 0;

    // 将占空比映射为CCR值（0~1000）
    auto ccr = static_cast<uint32_t>(1000 * _duty);

    switch (_channel)
    {
        case CH_A1:
            TIM9->CCR1 = ccr;
            break;
        case CH_A2:
            TIM9->CCR2 = ccr;
            break;
        case CH_B1:
            TIM12->CCR1 = ccr;
            break;
        case CH_B2:
            TIM12->CCR2 = ccr;
            break;
        case CH_ALL:
            // 同时设置全部四路
            TIM9->CCR1 = ccr;
            TIM9->CCR2 = ccr;
            TIM12->CCR1 = ccr;
            TIM12->CCR2 = ccr;
            break;
    }
}
