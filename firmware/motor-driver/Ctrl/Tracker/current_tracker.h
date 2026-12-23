/**
  ******************************************************************************
  * @file    current_tracker.h
  * @brief   电流追踪器模块头文件
  * @details 实现电机电流的平滑控制，支持电流斜坡
  *          用于在电流模式下平滑过渡到目标电流
  ******************************************************************************
  */

#ifndef STM32F103CBT6_CURRENT_TRACKER_H
#define STM32F103CBT6_CURRENT_TRACKER_H

#include <cstdint>

/**
 * @class CurrentTracker
 * @brief 电流追踪器类
 * @details 实现电流的软启动和软停止，通过积分方式实现平滑电流变化
 *          适用于需要对电流进行渐进式控制的应用场景，保护电机和驱动器
 */
class CurrentTracker {
public:
    /** @brief 输出的目标电流值，供控制器使用 */
    int32_t goCurrent = 0;

    /** @brief 默认构造函数 */
    CurrentTracker() = default;

    /**
     * @brief 初始化电流追踪器
     * @param ratedVelocityAcc 额定电流加速度（电流变化率）
     */
    void Init(int32_t ratedVelocityAcc);

    /**
     * @brief 设置电流加速度
     * @param _currentAcc 电流加速度（单位：电流/秒）
     */
    void SetCurrentAcc(int32_t _currentAcc);

    /**
     * @brief 开始新的电流跟踪任务
     * @param _realCurrent 当前实际电流
     * @details 重置积分器，将跟踪电流初始化为当前实际电流
     */
    void NewTask(int32_t _realCurrent);

    /**
     * @brief 计算软目标电流
     * @param _goalCurrent 目标电流
     * @details 根据电流加速度约束，计算从当前电流到目标电流的平滑过渡
     *          如果目标电流与当前电流差值大于加速度限制，则分步逼近
     */
    void CalcSoftGoal(int32_t _goalCurrent);

private:
    /** @brief 电流加速度（单位：电流/秒），控制电流变化的斜率 */
    int32_t currentAcc = 0;

    /** @brief 电流积分的余数，用于高精度积分 */
    int32_t currentIntegral = 0;

    /** @brief 当前跟踪电流，经过软计算后的电流值 */
    int32_t trackCurrent = 0;

    /**
     * @brief 计算电流积分
     * @param _current 电流增量
     * @details 将电流增量积分到跟踪电流，实现平滑的电流变化
     */
    void CalcCurrentIntegral(int32_t _current);
};

#endif //STM32F103CBT6_CURRENT_TRACKER_H