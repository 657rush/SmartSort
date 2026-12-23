/**
 * @file encoder.cpp
 * @brief 编码器驱动实现
 *
 * 通过在定时器溢出中断中维护软件圈数计数器，实现超过16位计数器范围的累计计数。
 */

#include "encoder.hpp"

/**
 * @brief 构造函数
 * @param _htim 定时器句柄
 * @param _cpr 编码器每圈脉冲数（CPR），默认4096
 * @param _inverse 是否反转计数方向，默认false
 */
Encoder::Encoder(TIM_HandleTypeDef *_htim, uint16_t _cpr, bool _inverse) :
    htim(_htim), config(Config_t{})
{
    config.cpr = _cpr;
    config.inverse = _inverse;
}

/**
 * @brief 获取编码器累计脉冲数
 *
 * 将软件圈数计数器（GetCntLoop）与硬件16位计数器（CNT）组合，
 * 得到64位累计值。公式：count = 圈数 * 65536 + CNT当前值
 * 当inverse为true时返回负值。
 *
 * @return 累计脉冲数
 */
int64_t Encoder::GetCount()
{
    int64_t count = GetCntLoop(htim->Instance) * 65536 + htim->Instance->CNT;

    return config.inverse ? -count : count;
}

/**
 * @brief 获取当前角度
 *
 * 角度 = 累计脉冲数 / 每圈脉冲数
 *
 * @param _useRAD 是否返回弧度值，默认false（返回圈数值）
 * @return 角度值（圈数或弧度）
 */
float Encoder::GetAngle(bool _useRAD)
{
    float angle = (float) GetCount() / (float) config.cpr;

    return _useRAD ? angle / RAD_TO_DEG : angle;
}

/**
 * @brief 启动编码器
 *
 * 清零软件圈数计数器，清零硬件CNT寄存器，
 * 启动定时器编码器模式并开启更新中断。
 */
void Encoder::Start()
{
    ClearCntLoop(htim->Instance);
    htim->Instance->CNT = 0;
    HAL_TIM_Encoder_Start_IT(htim, TIM_CHANNEL_ALL);
}
