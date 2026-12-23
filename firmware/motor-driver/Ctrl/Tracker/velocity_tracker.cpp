/**
  ******************************************************************************
  * @file    velocity_tracker.cpp
  * @brief   速度追踪器模块实现文件
  * @details 实现电机速度的平滑控制，支持加减速斜坡
  *          使用积分算法实现速度的渐进式变化，避免速度突变
  ******************************************************************************
  */

#include "velocity_tracker.h"
#include "motor_constants.h"

/**
 * @brief 初始化速度追踪器
 * @param ratedVelocityAcc 额定速度加速度
 */
void VelocityTracker::Init(int32_t ratedVelocityAcc) {
    SetVelocityAcc(ratedVelocityAcc);
}

/**
 * @brief 设置速度加速度
 * @param _velocityAcc 速度加速度值
 */
void VelocityTracker::SetVelocityAcc(int32_t _velocityAcc) {
    velocityAcc = _velocityAcc;
}

/**
 * @brief 开始新的速度跟踪任务
 * @param _realVelocity 当前实际速度
 * @details 重置积分器，将跟踪速度初始化为当前实际速度
 *          用于任务切换时，避免速度跳变
 */
void VelocityTracker::NewTask(int32_t _realVelocity) {
    velocityIntegral = 0;      // 重置积分器
    trackVelocity = _realVelocity;  // 初始化跟踪速度为当前速度
}

/**
 * @brief 计算软目标速度
 * @param _goalVelocity 目标速度
 * @details 根据加速度约束，计算从当前速度到目标速度的平滑过渡
 *
 * 算法逻辑：
 * 1. 计算目标速度与当前跟踪速度的差值
 * 2. 根据差值方向和大小，决定加速、减速或保持
 * 3. 调用积分函数更新速度，实现平滑过渡
 *
 * 特殊情况处理：
 * - 目标速度等于当前速度：直接到达目标
 * - 从正速度到负速度：先减速到0，再反向加速
 * - 从负速度到正速度：先减速到0，再正向加速
 */
void VelocityTracker::CalcSoftGoal(int32_t _goalVelocity) {
    int32_t deltaVelocity = _goalVelocity - trackVelocity;  // 速度差值

    // 目标速度等于当前跟踪速度，无需调整
    if (deltaVelocity == 0) {
        trackVelocity = _goalVelocity;
    }
    // 需要加速（目标速度大于当前速度）
    else if (deltaVelocity > 0) {
        // 当前速度非负，直接加速
        if (trackVelocity >= 0) {
            CalcVelocityIntegral(velocityAcc);  // 增加速度
            // 达到或超过目标速度，完成加速
            if (trackVelocity >= _goalVelocity) {
                velocityIntegral = 0;
                trackVelocity = _goalVelocity;
            }
        }
        // 当前速度为负，需要先减速到0，再正向加速
        else {
            CalcVelocityIntegral(velocityAcc);  // 增加速度（接近0）
            // 速度已经变为非负
            if (trackVelocity >= 0) {
                velocityIntegral = 0;
                trackVelocity = 0;  // 停在0速度
            }
        }
    }
    // 需要减速（目标速度小于当前速度）
    else if (deltaVelocity < 0) {
        // 当前速度非正，直接减速
        if (trackVelocity <= 0) {
            CalcVelocityIntegral(-velocityAcc);  // 减小速度（更负）
            // 达到或低于目标速度，完成减速
            if (trackVelocity <= _goalVelocity) {
                velocityIntegral = 0;
                trackVelocity = _goalVelocity;
            }
        }
        // 当前速度为正，需要先减速到0，再反向加速
        else {
            CalcVelocityIntegral(-velocityAcc);  // 减小速度（接近0）
            // 速度已经变为非正
            if (trackVelocity <= 0) {
                velocityIntegral = 0;
                trackVelocity = 0;  // 停在0速度
            }
        }
    }

    // 输出计算后的目标速度
    goVelocity = (int32_t) trackVelocity;
}

/**
 * @brief 计算速度积分
 * @param _velocity 速度加速度值
 * @details 将速度增量积分到跟踪速度
 *
 * 算法说明：
 * - velocityIntegral 累积加速度值
 * - trackVelocity 累加积分结果 / CONTROL_FREQUENCY
 * - velocityIntegral 保留余数用于下次计算，提高精度
 *
 * 示例（CONTROL_FREQUENCY = 1000）：
 * - 如果每次增加1000的加速度，则 trackVelocity 增加 1
 * - 余数累积，直到达到一个完整的单位
 */
void VelocityTracker::CalcVelocityIntegral(int32_t _velocity) {
    velocityIntegral += _velocity;  // 累加加速度
    // 积分结果除以控制频率得到实际速度增量
    trackVelocity += velocityIntegral / CONTROL_FREQUENCY;
    // 保留余数，提高积分精度
    velocityIntegral = velocityIntegral % CONTROL_FREQUENCY;
}