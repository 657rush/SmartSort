/**
  ******************************************************************************
  * @file    position_interpolator.cpp
  * @brief   位置插值器模块实现文件
  * @details 实现位置和速度的平滑插值算法
  ******************************************************************************
  */

#include "position_interpolator.h"
#include "motor_constants.h"

/**
  * @brief 初始化插值器
  */
void PositionInterpolator::Init() {
    // 插值器不需要特殊初始化
}

/**
  * @brief 开始新的插值任务
  * @param _realPosition 当前实际位置
  * @param _realVelocity 当前实际速度
  * @details 重置所有内部状态
  */
void PositionInterpolator::NewTask(int32_t _realPosition, int32_t _realVelocity) {
    recordPosition = _realPosition;         // 记录当前位置
    recordPositionLast = _realPosition;     // 记录上次位置
    estPosition = _realPosition;            // 初始化估算位置
    estVelocity = _realVelocity;            // 初始化估算速度
}

/**
  * @brief 计算软目标
  * @param _goalPosition 目标位置
  * @details 根据位置变化计算平滑的速度输出
  *
  * 算法说明：
  * - 记录目标位置的变化
  * - 使用积分方式计算平滑的速度
  * - 低通滤波减少速度抖动
  *
  * 公式：
  * v = (Δpos * f + 63*v) / 64
  */
void PositionInterpolator::CalcSoftGoal(int32_t _goalPosition) {
    // 记录位置变化
    recordPositionLast = recordPosition;
    recordPosition = _goalPosition;

    /**
     * 速度积分计算（低通滤波）
     * 使用积分累加器提高精度
     * 公式：v = (Δpos * f + 63*v) / 64
     */
    estPositionIntegral += (((recordPosition - recordPositionLast) * CONTROL_FREQUENCY) +
                            ((estVelocity << 6) - estVelocity));  // 低通滤波项
    estVelocity = estPositionIntegral >> 6;  // 除以64
    estPositionIntegral -= (estVelocity << 6);

    // 更新输出
    estPosition = recordPosition;
    goPosition = estPosition;
    goVelocity = estVelocity;
}