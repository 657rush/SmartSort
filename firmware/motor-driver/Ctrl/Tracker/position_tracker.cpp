/**
  ******************************************************************************
  * @file    position_tracker.cpp
  * @brief   位置追踪器模块实现文件
  * @details 实现位置控制的轨迹规划，支持梯形/S形速度曲线
  *          根据目标位置和额定速度，自动规划加速、匀速、减速阶段
  ******************************************************************************
  */

#include "position_tracker.h"
#include "motor_constants.h"

/**
 * @brief 初始化位置追踪器
 * @param ratedVelocityAcc 额定速度加速度
 */
void PositionTracker::Init(int32_t ratedVelocityAcc)
{
    SetVelocityAcc(ratedVelocityAcc);

    /**
     * 设置锁定刹车速度阈值
     * 当速度低于此值时，可以直接刹车锁定
     * 最佳值为 ratedMoveAcc / 1000
     * 这样可以在低速时快速停止，减少停车时的抖动
     */
    speedLockingBrake = ratedVelocityAcc / 1000;
}

/**
 * @brief 设置速度加速度
 * @param value 加速度和减速度值
 */
void PositionTracker::SetVelocityAcc(int32_t value)
{
    velocityUpAcc = value;   // 设置加速度
    velocityDownAcc = value; // 设置减速度
    speedLockingBrake = value / 1000; // 同步锁定刹车速度阈值（含 CAN 0x14 动态改加速度）
    /**
     * 计算快速减速系数
     * 用于计算从当前速度减到0所需的距离
     * 公式：s = v² / (2 * a)
     * quickVelocityDownAcc = 1 / (2 * velocityDownAcc)
     */
    quickVelocityDownAcc = 0.5f / (float) velocityDownAcc;
}

/**
 * @brief 开始新的位置跟踪任务
 * @param real_location 当前实际位置
 * @param real_speed 当前实际速度
 * @details 重置所有内部状态，用于任务开始或切换时
 */
void PositionTracker::NewTask(int32_t real_location, int32_t real_speed)
{
    velocityIntegral = 0;       // 重置速度积分
    trackVelocity = real_speed; // 初始化跟踪速度
    positionIntegral = 0;      // 重置位置积分
    trackPosition = real_location; // 初始化跟踪位置
}

/**
 * @brief 计算软目标位置和速度
 * @param _goalPosition 目标位置
 * @param ratedVelocity 额定速度（最大速度限制）
 *
 * @details 根据目标位置和额定速度，自动规划运动轨迹
 *
 * 算法流程：
 * 1. 计算位置差值
 * 2. 判断运动方向和阶段（到达/接近/离开/掉头）
 * 3. 计算减速距离，决定是否开始减速
 * 4. 更新速度和位置
 *
 * 特殊情况处理：
 * - 位置已到达：根据速度决定刹车或锁定
 * - 速度为0：根据方向决定加速方向
 * - 需要掉头：先减速到0，再反向加速
 */
void PositionTracker::CalcSoftGoal(int32_t _goalPosition, int32_t ratedVelocity)
{
    int32_t deltaPosition = _goalPosition - trackPosition;  // 位置差值

    // ========== 情况1：位置已到达 ==========
    if (deltaPosition == 0)
    {
        // 检查速度是否在锁定范围内
        if ((trackVelocity >= -speedLockingBrake) && (trackVelocity <= speedLockingBrake))
        {
            // 速度很低，直接锁定
            velocityIntegral = 0;
            trackVelocity = 0;
            positionIntegral = 0;
        }
        // 正向速度，负向减速
        else if (trackVelocity > 0)
        {
            CalcVelocityIntegral(-velocityDownAcc);
            if (trackVelocity <= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
        // 负向速度，正向减速
        else if (trackVelocity < 0)
        {
            CalcVelocityIntegral(velocityDownAcc);
            if (trackVelocity >= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
    }
    // ========== 情况2：位置未到达 ==========
    else
    {
        // 当前速度为0，需要启动
        if (trackVelocity == 0)
        {
            if (deltaPosition > 0)
            {
                // 目标在正方向，正向加速
                CalcVelocityIntegral(velocityUpAcc);
            } else
            {
                // 目标在负方向，负向加速
                CalcVelocityIntegral(-velocityUpAcc);
            }
        }
        // 正向运动中（目标在正方向，当前也在正向）
        else if ((deltaPosition > 0) && (trackVelocity > 0))
        {
            // 速度未达到额定速度
            if (trackVelocity <= ratedVelocity)
            {
                /**
                 * 计算减速距离
                 * 从当前速度减到0需要的距离
                 * s = v² * quickVelocityDownAcc
                 */
                auto need_down_location = (int32_t) ((float) trackVelocity *
                                                     (float) trackVelocity *
                                                     (float) quickVelocityDownAcc);

                // 如果剩余距离大于减速距离，继续加速
                if (abs(deltaPosition) > need_down_location)
                {
                    if (trackVelocity < ratedVelocity)
                    {
                        // 未达到额定速度，继续加速
                        CalcVelocityIntegral(velocityUpAcc);
                        if (trackVelocity >= ratedVelocity)
                        {
                            velocityIntegral = 0;
                            trackVelocity = ratedVelocity;
                        }
                    } else if (trackVelocity > ratedVelocity)
                    {
                        // 超过额定速度，减速
                        CalcVelocityIntegral(-velocityDownAcc);
                    }
                }
                // 剩余距离不足以减速
                else
                {
                    CalcVelocityIntegral(-velocityDownAcc);
                    if (trackVelocity <= 0)
                    {
                        velocityIntegral = 0;
                        trackVelocity = 0;
                    }
                }
            }
            // 速度已超过额定速度，需要减速
            else
            {
                CalcVelocityIntegral(-velocityDownAcc);
                if (trackVelocity <= 0)
                {
                    velocityIntegral = 0;
                    trackVelocity = 0;
                }
            }
        }
        // 负向运动中（目标在负方向，当前也在负向）
        else if ((deltaPosition < 0) && (trackVelocity < 0))
        {
            // 速度未达到额定速度（负值）
            if (trackVelocity >= -ratedVelocity)
            {
                // 计算减速距离
                auto need_down_location = (int32_t) ((float) trackVelocity *
                                                     (float) trackVelocity *
                                                     (float) quickVelocityDownAcc);

                // 如果剩余距离大于减速距离，继续加速（更负）
                if (abs(deltaPosition) > need_down_location)
                {
                    if (trackVelocity > -ratedVelocity)
                    {
                        // 未达到额定速度（负），继续加速
                        CalcVelocityIntegral(-velocityUpAcc);
                        if (trackVelocity <= -ratedVelocity)
                        {
                            velocityIntegral = 0;
                            trackVelocity = -ratedVelocity;
                        }
                    } else if (trackVelocity < -ratedVelocity)
                    {
                        // 超过额定速度，减速
                        CalcVelocityIntegral(velocityDownAcc);
                    }
                }
                // 剩余距离不足以减速
                else
                {
                    CalcVelocityIntegral(velocityDownAcc);
                    if (trackVelocity >= 0)
                    {
                        velocityIntegral = 0;
                        trackVelocity = 0;
                    }
                }
            }
            // 速度已超过额定速度（负值更小），需要减速
            else
            {
                CalcVelocityIntegral(velocityDownAcc);
                if (trackVelocity >= 0)
                {
                    velocityIntegral = 0;
                    trackVelocity = 0;
                }
            }
        }
        // 掉头情况1：正向运动中但目标在负方向
        else if ((deltaPosition < 0) && (trackVelocity > 0))
        {
            CalcVelocityIntegral(-velocityDownAcc);
            if (trackVelocity <= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
        // 掉头情况2：负向运动中但目标在正方向
        else if (((deltaPosition > 0) && (trackVelocity < 0)))
        {
            CalcVelocityIntegral(velocityDownAcc);
            if (trackVelocity >= 0)
            {
                velocityIntegral = 0;
                trackVelocity = 0;
            }
        }
    }

    // ========== 更新位置 ==========
    CalcPositionIntegral(trackVelocity);

    // ========== 输出结果 ==========
    go_location = (int32_t) trackPosition;
    go_velocity = (int32_t) trackVelocity;
}

/**
 * @brief 计算位置积分
 * @param value 当前速度
 * @details 将速度积分到位置
 */
void PositionTracker::CalcPositionIntegral(int32_t value)
{
    positionIntegral += value;  // 累加速度
    trackPosition += positionIntegral / CONTROL_FREQUENCY;  // 计算位移
    positionIntegral = positionIntegral % CONTROL_FREQUENCY;  // 保留余数
}

/**
 * @brief 计算速度积分
 * @param value 速度加速度
 * @details 将加速度积分到速度
 */
void PositionTracker::CalcVelocityIntegral(int32_t value)
{
    velocityIntegral += value;  // 累加加速度
    trackVelocity += velocityIntegral / CONTROL_FREQUENCY;  // 计算速度
    velocityIntegral = velocityIntegral % CONTROL_FREQUENCY;  // 保留余数
}