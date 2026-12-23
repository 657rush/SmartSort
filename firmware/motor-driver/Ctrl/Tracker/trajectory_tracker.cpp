/**
  ******************************************************************************
  * @file    trajectory_tracker.cpp
  * @brief   轨迹追踪器模块实现文件
  * @details 实现位置和速度的轨迹规划，支持动态速度规划
  *          根据目标位置和速度动态计算所需加速度，实现平滑运动
  ******************************************************************************
  */

#include "trajectory_tracker.h"
#include "motor_constants.h"

/**
 * @brief 初始化轨迹追踪器
 * @param ratedVelocityAcc 额定速度加速度
 * @param _updateTimeout 更新超时时间（毫秒）
 */
void TrajectoryTracker::Init(int32_t ratedVelocityAcc, int32_t _updateTimeout) {
    //SetSlowDownVelocityAcc(config->ratedVelocityAcc / 10);
    SetSlowDownVelocityAcc(ratedVelocityAcc);  // 设置减速加速度
    updateTimeout = _updateTimeout;  // 设置超时阈值
}

/**
 * @brief 设置减速时的加速度
 * @param value 减速加速度值
 */
void TrajectoryTracker::SetSlowDownVelocityAcc(int32_t value) {
    velocityDownAcc = value;
}

/**
 * @brief 开始新的轨迹跟踪任务
 * @param real_location 当前实际位置
 * @param real_speed 当前实际速度
 * @details 重置所有内部状态，用于任务开始或切换时
 */
void TrajectoryTracker::NewTask(int32_t real_location, int32_t real_speed) {
    updateTime = 0;                    // 重置更新时间
    overtimeFlag = false;              // 清除超时标志
    dynamicVelocityAccRemainder = 0;    // 重置加速度余数
    velocityNow = real_speed;           // 初始化当前速度
    velovityNowRemainder = 0;           // 重置速度余数
    positionNow = real_location;        // 初始化当前位置
}

/**
 * @brief 计算软目标轨迹
 * @param _goalPosition 目标位置
 * @param _goalVelocity 目标速度
 * @details 根据目标位置和速度，动态计算运动轨迹
 *
 * 算法流程：
 * 1. 检测目标是否变化
 *    - 如果目标变化，重新计算动态加速度
 *    - 如果目标未变化，更新超时计时器
 *
 * 2. 超时处理
 *    - 超时后进入减速停车模式
 *    - 根据当前速度方向减速到0
 *
 * 3. 动态加速度控制
 *    - 根据当前位置和目标位置的差值计算所需加速度
 *    - 通过积分更新速度和位置
 */
void TrajectoryTracker::CalcSoftGoal(int32_t _goalPosition, int32_t _goalVelocity) {
    // ========== 目标更新检测 ==========
    if (_goalVelocity != recordVelocity || _goalPosition != recordPosition) {
        // 目标发生变化，重置状态
        updateTime = 0;  // 重置更新时间
        recordVelocity = _goalVelocity;  // 记录新目标速度
        recordPosition = _goalPosition;   // 记录新目标位置

        /**
         * 动态加速度计算（运动学公式）：
         * 根据位移和速度变化计算所需加速度
         * a = (v² - v₀²) / (2 * s)
         * 其中：v = 目标速度, v₀ = 当前速度, s = 位移
         */
        dynamicVelocityAcc = (int32_t) ((float) (_goalVelocity + velocityNow) *
                                        (float) (_goalVelocity - velocityNow) /
                                        (float) (2 * (_goalPosition - positionNow)));

        overtimeFlag = false;  // 清除超时标志
    } else {
        // 目标未变化，累加超时时间
        if (updateTime >= (updateTimeout * 1000))
            overtimeFlag = true;  // 达到超时阈值，设置超时标志
        else
            updateTime += CONTROL_PERIOD;  // 累加控制周期
    }

    // ========== 超时减速处理 ==========
    if (overtimeFlag) {
        // 超时后进入减速停车模式
        if (velocityNow == 0) {
            // 速度已为0，无需处理
            dynamicVelocityAccRemainder = 0;
        } else if (velocityNow > 0) {
            // 正向速度，负向减速
            CalcVelocityIntegral(-velocityDownAcc);
            if (velocityNow <= 0) {
                dynamicVelocityAccRemainder = 0;
                velocityNow = 0;  // 停在0速度
            }
        } else {
            // 负向速度，正向减速
            CalcVelocityIntegral(velocityDownAcc);
            if (velocityNow >= 0) {
                dynamicVelocityAccRemainder = 0;
                velocityNow = 0;  // 停在0速度
            }
        }
    } else {
        // 正常模式，使用动态加速度更新速度
        CalcVelocityIntegral(dynamicVelocityAcc);
    }

    // ========== 位置积分 ==========
    CalcPositionIntegral(velocityNow);

    // ========== 输出结果 ==========
    goPosition = positionNow;  // 输出目标位置
    goVelocity = velocityNow;  // 输出目标速度
}

/**
 * @brief 计算速度积分
 * @param value 速度加速度
 * @details 使用积分方式更新速度，包含余数累积以提高精度
 *
 * 算法：
 * 1. 累加加速度到余数变量
 * 2. 计算实际速度增量（余数 / 控制频率）
 * 3. 保留余数用于下次计算
 */
void TrajectoryTracker::CalcVelocityIntegral(int32_t value) {
    dynamicVelocityAccRemainder += value;  // 累加加速度到余数
    velocityNow += dynamicVelocityAccRemainder / CONTROL_FREQUENCY;  // 计算速度增量
    dynamicVelocityAccRemainder = dynamicVelocityAccRemainder % CONTROL_FREQUENCY;  // 保留余数
}

/**
 * @brief 计算位置积分
 * @param value 当前速度
 * @details 使用积分方式更新位置，包含余数累积以提高精度
 *
 * 算法：
 * 1. 累加速度到余数变量
 * 2. 计算实际位移增量（余数 / 控制频率）
 * 3. 保留余数用于下次计算
 */
void TrajectoryTracker::CalcPositionIntegral(int32_t value) {
    velovityNowRemainder += value;  // 累加速度到余数
    positionNow += velovityNowRemainder / CONTROL_FREQUENCY;  // 计算位移增量
    velovityNowRemainder = velovityNowRemainder % CONTROL_FREQUENCY;  // 保留余数
}