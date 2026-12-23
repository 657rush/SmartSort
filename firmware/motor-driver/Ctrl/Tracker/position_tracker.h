/**
  ******************************************************************************
  * @file    position_tracker.h
  * @brief   位置追踪器模块头文件
  * @details 实现位置和速度的梯形/曲线轨迹规划
  *          支持自动加减速，可在到达目标位置前自动减速
  ******************************************************************************
  */

#ifndef STM32F103CBT6_POSITION_TRACKER_H
#define STM32F103CBT6_POSITION_TRACKER_H

#include <cstdint>
#include "math.h"

/**
 * @class PositionTracker
 * @brief 位置追踪器类
 * @details 实现位置控制的轨迹规划，支持梯形速度曲线
 *
 * 主要功能：
 * - 位置跟踪：计算到达目标位置需要的位移
 * - 速度规划：根据当前位置和目标位置，自动规划加减速
 * - 停车检测：当位置到达且速度较低时锁定电机
 *
 * 算法特点：
 * - 根据速度计算减速距离
 * - 在合适时机切换加速/匀速/减速阶段
 * - 低速时进入锁定刹车模式
 */
class PositionTracker {
public:
    /** @brief 默认构造函数 */
    PositionTracker() = default;

    /** @brief 输出的目标位置，供控制器使用 */
    int32_t go_location = 0;

    /** @brief 输出的目标速度，供控制器使用 */
    int32_t go_velocity = 0;

    /**
     * @brief 初始化位置追踪器
     * @param ratedVelocityAcc 额定速度加速度
     */
    void Init(int32_t ratedVelocityAcc);

    /**
     * @brief 设置速度加速度
     * @param value 加速度和减速度值
     */
    void SetVelocityAcc(int32_t value);

    /**
     * @brief 开始新的位置跟踪任务
     * @param real_location 当前实际位置
     * @param real_speed 当前实际速度
     * @details 重置所有内部状态，初始化位置和速度
     */
    void NewTask(int32_t real_location, int32_t real_speed);

    /**
     * @brief 计算软目标位置和速度
     * @param _goalPosition 目标位置
     * @param ratedVelocity 额定速度（最大速度限制）
     * @details 根据目标位置和额定速度，自动规划运动轨迹
     *          包含加速、匀速、减速阶段的自动切换
     */
    void CalcSoftGoal(int32_t _goalPosition, int32_t ratedVelocity);

private:
    /** @brief 加速加速度 */
    int32_t velocityUpAcc = 0;

    /** @brief 减速加速度 */
    int32_t velocityDownAcc = 0;

    /** @brief 快速减速加速度系数（用于计算减速距离） */
    float quickVelocityDownAcc = 0;

    /** @brief 锁定刹车速度阈值（速度低于此值时可进入刹车锁定） */
    int32_t speedLockingBrake = 0;

    /** @brief 速度积分余数 */
    int32_t velocityIntegral = 0;

    /** @brief 跟踪速度（经过软计算后的速度值） */
    int32_t trackVelocity = 0;

    /** @brief 位置积分余数 */
    int32_t positionIntegral = 0;

    /** @brief 跟踪位置（经过软计算后的位置值） */
    int32_t trackPosition = 0;

    /**
     * @brief 计算速度积分
     * @param value 速度加速度
     */
    void CalcVelocityIntegral(int32_t value);

    /**
     * @brief 计算位置积分
     * @param value 当前速度
     */
    void CalcPositionIntegral(int32_t value);
};

#endif //STM32F103CBT6_POSITION_TRACKER_H