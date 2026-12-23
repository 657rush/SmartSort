/**
  ******************************************************************************
  * @file    current_tracker.cpp
  * @brief   电流追踪器模块实现文件
  * @details 实现电机电流的平滑控制，支持电流斜坡
  *          使用积分算法实现电流的渐进式变化，避免电流突变
  ******************************************************************************
  */

#include "motor_constants.h"
#include "current_tracker.h"

/**
 * @brief 初始化电流追踪器
 * @param ratedVelocityAcc 额定电流加速度
 */
void CurrentTracker::Init(int32_t ratedVelocityAcc) {
    SetCurrentAcc(ratedVelocityAcc);
}

/**
 * @brief 开始新的电流跟踪任务
 * @param _realCurrent 当前实际电流
 * @details 重置积分器，将跟踪电流初始化为当前实际电流
 *          用于任务切换时，避免电流跳变
 */
void CurrentTracker::NewTask(int32_t _realCurrent) {
    currentIntegral = 0;     // 重置积分器
    trackCurrent = _realCurrent;  // 初始化跟踪电流为当前电流
}

/**
 * @brief 计算软目标电流
 * @param _goalCurrent 目标电流
 * @details 根据电流加速度约束，计算从当前电流到目标电流的平滑过渡
 *
 * 算法逻辑：
 * 1. 计算目标电流与当前跟踪电流的差值
 * 2. 根据差值方向和大小，决定增电流、减电流或保持
 * 3. 调用积分函数更新电流，实现平滑过渡
 *
 * 特殊情况处理：
 * - 目标电流等于当前电流：直接到达目标
 * - 从正电流到负电流：先减小到0，再反向增加
 * - 从负电流到正电流：先增大到0，再正向增加
 */
void CurrentTracker::CalcSoftGoal(int32_t _goalCurrent) {
    int32_t deltaCurrent = _goalCurrent - trackCurrent;  // 电流差值

    // 目标电流等于当前跟踪电流，无需调整
    if (deltaCurrent == 0) {
        trackCurrent = _goalCurrent;
    }
    // 需要增加电流（目标电流大于当前电流）
    else if (deltaCurrent > 0) {
        // 当前电流非负，直接增加
        if (trackCurrent >= 0) {
            CalcCurrentIntegral(currentAcc);  // 增加电流
            // 达到或超过目标电流，完成增加
            if (trackCurrent >= _goalCurrent) {
                currentIntegral = 0;
                trackCurrent = _goalCurrent;
            }
        }
        // 当前电流为负，需要先增加到0，再正向增加
        else {
            CalcCurrentIntegral(currentAcc);  // 增加电流（接近0）
            // 电流已经变为非负
            if ((int32_t) trackCurrent >= 0) {
                currentIntegral = 0;
                trackCurrent = 0;  // 停在0电流
            }
        }
    }
    // 需要减小电流（目标电流小于当前电流）
    else if (deltaCurrent < 0) {
        // 当前电流非正，直接减小
        if (trackCurrent <= 0) {
            CalcCurrentIntegral(-currentAcc);  // 减小电流（更负）
            // 达到或低于目标电流，完成减小
            if ((int32_t) trackCurrent <= (int32_t) _goalCurrent) {
                currentIntegral = 0;
                trackCurrent = _goalCurrent;
            }
        }
        // 当前电流为正，需要先减小到0，再反向减小
        else {
            CalcCurrentIntegral(-currentAcc);  // 减小电流（接近0）
            // 电流已经变为非正
            if ((int32_t) trackCurrent <= 0) {
                currentIntegral = 0;
                trackCurrent = 0;  // 停在0电流
            }
        }
    }

    // 输出计算后的目标电流
    goCurrent = (int32_t) trackCurrent;
}

/**
 * @brief 计算电流积分
 * @param _current 电流加速度值
 * @details 将电流增量积分到跟踪电流
 *
 * 算法说明：
 * - currentIntegral 累积加速度值
 * - trackCurrent 累加积分结果 / CONTROL_FREQUENCY
 * - currentIntegral 保留余数用于下次计算，提高精度
 *
 * 示例（CONTROL_FREQUENCY = 1000）：
 * - 如果每次增加1000的加速度，则 trackCurrent 增加 1
 * - 余数累积，直到达到一个完整的单位
 */
void CurrentTracker::CalcCurrentIntegral(int32_t _current) {
    currentIntegral += _current;  // 累加加速度
    // 积分结果除以控制频率得到实际电流增量
    trackCurrent += currentIntegral / CONTROL_FREQUENCY;
    // 保留余数，提高积分精度
    currentIntegral = currentIntegral % CONTROL_FREQUENCY;
}

/**
 * @brief 设置电流加速度
 * @param _currentAcc 电流加速度值
 */
void CurrentTracker::SetCurrentAcc(int32_t _currentAcc) {
    currentAcc = _currentAcc;
}