/**
  ******************************************************************************
  * @file    position_interpolator.h
  * @brief   位置插值器模块头文件
  * @details 实现位置和速度的平滑插值，用于STEP/DIR模式
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_POSITION_INTERPOLATOR_H
#define STEPPER_MOTOR_DRIVER_POSITION_INTERPOLATOR_H

#include <cstdint>

/**
  * @class PositionInterpolator
  * @brief 位置插值器类
  * @details 实现位置和速度的平滑插值
  *
  * 主要用途：
  * - STEP/DIR模式下的位置插值
  * - 平滑的速度估算
  *
  * 算法特点：
  * - 使用积分方式计算位置
  * - 低通滤波减少速度抖动
  */
class PositionInterpolator {
public:
    int32_t goPosition = 0;  /**< 输出的目标位置 */
    int32_t goVelocity = 0;  /**< 输出的目标速度 */

    /** @brief 默认构造函数 */
    PositionInterpolator() = default;

    /**
     * @brief 初始化插值器
     */
    void Init();

    /**
     * @brief 开始新的插值任务
     * @param _realPosition 当前实际位置
     * @param _realVelocity 当前实际速度
     */
    void NewTask(int32_t _realPosition, int32_t _realVelocity);

    /**
     * @brief 计算软目标
     * @param _goalPosition 目标位置
     * @details 根据位置变化计算平滑的速度输出
     */
    void CalcSoftGoal(int32_t _goalPosition);

private:
    int32_t recordPosition = 0;       /**< 记录的位置 */
    int32_t recordPositionLast = 0;    /**< 上次记录的位置 */
    int32_t estPosition = 0;           /**< 估算位置 */
    int32_t estPositionIntegral = 0;   /**< 位置积分累加器 */
    int32_t estVelocity = 0;           /**< 估算速度 */
};

#endif //STEPPER_MOTOR_DRIVER_POSITION_INTERPOLATOR_H