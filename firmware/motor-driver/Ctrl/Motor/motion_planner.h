/**
  ******************************************************************************
  * @file    motion_planner.h
  * @brief   运动规划器模块头文件
  * @details 整合多个追踪器（位置、速度、电流、轨迹、插值）
  *          提供统一的运动规划接口
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_MOTION_PLANNER_H
#define STEPPER_MOTOR_DRIVER_MOTION_PLANNER_H

#include <cstdint>

#include <cstdint>
#include "current_tracker.h"
#include "velocity_tracker.h"
#include "position_tracker.h"
#include "trajectory_tracker.h"
#include "position_interpolator.h"

/**
  * @brief 运动参数结构体
  * @details 定义电机的基本运动参数
  */
typedef struct {
    int32_t encoderHomeOffset;     /**< 编码器原点偏移 */
    int32_t caliCurrent;           /**< 校准电流 */
    int32_t ratedCurrent;         /**< 额定电流 */
    int32_t ratedVelocity;        /**< 额定速度 */
    int32_t ratedVelocityAcc;     /**< 额定加速度 */
    int32_t ratedCurrentAcc;      /**< 额定电流变化率 */
} MotionParameters_t;

/**
  * @class MotionPlanner
  * @brief 运动规划器类
  * @details 整合多种追踪器，提供统一的运动规划接口
  *
  * 包含的追踪器：
  * - PositionTracker：位置追踪器（梯形速度曲线）
  * - VelocityTracker：速度追踪器（速度平滑）
  * - CurrentTracker：电流追踪器（电流平滑）
  * - TrajectoryTracker：轨迹追踪器（复杂轨迹规划）
  * - PositionInterpolator：位置插值器（STEP/DIR模式）
  */
class MotionPlanner {
public:
    /**
     * @brief 构造函数
     * @param _current 电流追踪器指针
     * @param _velocity 速度追踪器指针
     * @param _position 位置追踪器指针
     * @param _interpolator 位置插值器指针
     * @param _trajectory 轨迹追踪器指针
     */
    MotionPlanner(
            CurrentTracker *_current,
            VelocityTracker *_velocity,
            PositionTracker *_position,
            PositionInterpolator *_interpolator,
            TrajectoryTracker *_trajectory
    ) {
        currentTracker = _current;
        velocityTracker = _velocity;
        positionTracker = _position;
        positionInterpolator = _interpolator;
        trajectoryTracker = _trajectory;
    }

    CurrentTracker *currentTracker = nullptr;      /**< 电流追踪器 */
    VelocityTracker *velocityTracker = nullptr;    /**< 速度追踪器 */
    PositionTracker *positionTracker = nullptr;    /**< 位置追踪器 */
    PositionInterpolator *positionInterpolator = nullptr;  /**< 位置插值器 */
    TrajectoryTracker *trajectoryTracker = nullptr;  /**< 轨迹追踪器 */

    /**
     * @brief 绑定运动参数配置
     * @param _config 运动参数指针
     * @details 初始化所有追踪器
     */
    void AttachConfig(MotionParameters_t *_config);

private:
    MotionParameters_t *config = nullptr;  /**< 运动参数配置 */
};

#endif //STEPPER_MOTOR_DRIVER_MOTION_PLANNER_H