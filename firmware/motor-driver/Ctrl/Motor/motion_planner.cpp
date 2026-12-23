/**
  ******************************************************************************
  * @file    motion_planner.cpp
  * @brief   运动规划器模块实现文件
  * @details 初始化和配置所有追踪器
  ******************************************************************************
  */

#include "motion_planner.h"

/**
  * @brief 绑定运动参数配置
  * @param _config 运动参数指针
  * @details 使用配置参数初始化所有追踪器
  *
  * 初始化的追踪器：
  * - CurrentTracker：使用 ratedVelocityAcc 作为电流加速度
  * - VelocityTracker：使用 ratedVelocityAcc 作为速度加速度
  * - PositionTracker：使用 ratedVelocityAcc 作为加速度
  * - PositionInterpolator：初始化
  * - TrajectoryTracker：使用 ratedVelocityAcc 和 200ms 超时
  */
void MotionPlanner::AttachConfig(MotionParameters_t *_config) {
    config = _config;

    // 初始化各追踪器
    currentTracker->Init(_config->ratedVelocityAcc);     // 电流追踪器
    velocityTracker->Init(_config->ratedVelocityAcc);     // 速度追踪器
    positionTracker->Init(_config->ratedVelocityAcc);   // 位置追踪器
    positionInterpolator->Init();                       // 位置插值器
    trajectoryTracker->Init(_config->ratedVelocityAcc, 200);  // 轨迹追踪器（200ms超时）
}