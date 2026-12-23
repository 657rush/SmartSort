/**
  ******************************************************************************
  * @file    velocity_tracker.h
  * @brief   速度追踪器模块头文件
  * @details 实现电机速度的平滑控制，支持加减速斜坡
  *          用于在速度模式下平滑过渡到目标速度
  ******************************************************************************
  */

#ifndef STM32F103CBT6_VELOCITY_TRACKER_H
#define STM32F103CBT6_VELOCITY_TRACKER_H

#include <cstdint>

/**
 * @class VelocityTracker
 * @brief 速度追踪器类
 * @details 实现速度的软启动和软停止，通过积分方式实现平滑加减速
 *          适用于需要对速度进行渐进式控制的应用场景
 */
class VelocityTracker {
public:
    /** @brief 默认构造函数 */
    VelocityTracker() = default;

    /** @brief 输出的目标速度值，供控制器使用 */
    int32_t goVelocity = 0;

    /**
     * @brief 初始化速度追踪器
     * @param ratedVelocityAcc 额定速度加速度（速度变化率，单位：速度/秒）
     */
    void Init(int32_t ratedVelocityAcc);

    /**
     * @brief 设置速度加速度
     * @param _velocityAcc 速度加速度（单位：速度/秒）
     */
    void SetVelocityAcc(int32_t _velocityAcc);

    /**
     * @brief 开始新的速度跟踪任务
     * @param _realVelocity 当前实际速度
     * @details 重置积分器，将跟踪速度初始化为当前实际速度
     */
    void NewTask(int32_t _realVelocity);

    /**
     * @brief 计算软目标速度
     * @param _goalVelocity 目标速度
     * @details 根据加速度约束，计算从当前速度到目标速度的平滑过渡
     *          如果目标速度与当前速度差值大于加速度限制，则分步逼近
     */
    void CalcSoftGoal(int32_t _goalVelocity);

private:
    /** @brief 速度加速度（单位：速度/秒），控制加减速的斜率 */
    int32_t velocityAcc = 0;

    /** @brief 速度积分的余数，用于高精度积分 */
    int32_t velocityIntegral = 0;

    /** @brief 当前跟踪速度，经过软计算后的速度值 */
    int32_t trackVelocity = 0;

    /**
     * @brief 计算速度积分
     * @param _velocity 速度增量
     * @details 将速度增量积分到跟踪速度，实现平滑的速度变化
     *          使用 CONTROL_FREQUENCY 作为积分分频，提高精度
     */
    void CalcVelocityIntegral(int32_t _velocity);
};

#endif //STM32F103CBT6_VELOCITY_TRACKER_H