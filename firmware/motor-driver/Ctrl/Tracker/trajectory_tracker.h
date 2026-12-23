/**
  ******************************************************************************
  * @file    trajectory_tracker.h
  * @brief   轨迹追踪器模块头文件
  * @details 实现位置和速度的轨迹规划，支持动态速度规划
  *          用于运动控制中的轨迹生成和跟踪
  ******************************************************************************
  */

#ifndef STM32F103CBT6_TRAJECTORY_TRACKER_H
#define STM32F103CBT6_TRAJECTORY_TRACKER_H

#include <cstdint>

/**
 * @class TrajectoryTracker
 * @brief 轨迹追踪器类
 * @details 实现位置和速度的联合轨迹规划
 *          支持动态加速度计算，可根据目标位置和速度自动规划运动轨迹
 *
 * 主要功能：
 * - 位置跟踪：计算到达目标位置需要的位移
 * - 速度规划：根据目标速度动态调整加速度
 * - 超时处理：长时间无新目标时进入减速停车模式
 */
class TrajectoryTracker {
public:
    /** @brief 默认构造函数 */
    TrajectoryTracker() = default;

    /** @brief 输出的目标位置，供控制器使用 */
    int32_t goPosition = 0;

    /** @brief 输出的目标速度，供控制器使用 */
    int32_t goVelocity = 0;

    /**
     * @brief 初始化轨迹追踪器
     * @param ratedVelocityAcc 额定速度加速度
     * @param _updateTimeout 更新超时时间（毫秒）
     * @details 设置减速度加速度和目标更新超时时间
     */
    void Init(int32_t ratedVelocityAcc, int32_t _updateTimeout);

    /**
     * @brief 设置减速时的加速度
     * @param value 减速加速度值
     */
    void SetSlowDownVelocityAcc(int32_t value);

    /**
     * @brief 开始新的轨迹跟踪任务
     * @param real_location 当前实际位置
     * @param real_speed 当前实际速度
     * @details 重置所有内部状态，初始化位置和速度
     */
    void NewTask(int32_t real_location, int32_t real_speed);

    /**
     * @brief 计算软目标轨迹
     * @param _goalPosition 目标位置
     * @param _goalVelocity 目标速度
     * @details 根据目标位置和速度，动态计算运动轨迹
     *          包含加速度规划、位置积分和超时处理
     */
    void CalcSoftGoal(int32_t _goalPosition, int32_t _goalVelocity);

private:
    /** @brief 减速加速度（用于到达目标后的减速） */
    int32_t velocityDownAcc = 0;

    /** @brief 动态加速度（根据轨迹计算得出） */
    int32_t dynamicVelocityAcc = 0;

    /** @brief 更新时间计数器 */
    int32_t updateTime = 0;

    /** @brief 更新超时阈值（微秒），超时后进入减速停车模式 */
    int32_t updateTimeout = 200; // (ms) motion set-points cmd max interval

    /** @brief 超时标志，true 表示已超时需要减速停车 */
    bool overtimeFlag = false;

    /** @brief 记录的目标速度（上一次更新的目标速度） */
    int32_t recordVelocity = 0;

    /** @brief 记录的目标位置（上一次更新的目标位置） */
    int32_t recordPosition = 0;

    /** @brief 动态加速度积分余数 */
    int32_t dynamicVelocityAccRemainder = 0;

    /** @brief 当前速度 */
    int32_t velocityNow = 0;

    /** @brief 速度积分余数 */
    int32_t velovityNowRemainder = 0;

    /** @brief 当前跟踪位置 */
    int32_t positionNow = 0;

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

#endif //STM32F103CBT6_TRAJECTORY_TRACKER_H