/**
  ******************************************************************************
  * @file    motor.cpp
  * @brief   电机控制类实现文件
  * @details 实现电机的高层控制逻辑，包括闭环控制、运动规划和状态管理
  *          在20kHz中断中调用Tick20kHz()执行控制
  ******************************************************************************
  */

#include <cmath>
#include <cstdio>
#include "motor.h"
#include "motor_constants.h"

/**
  * @brief 闭环控制主函数
  * @details 在20kHz定时器中断中调用，执行完整的电机控制流程
  *
  * 执行顺序：
  * 1. 首次调用：初始化位置
  * 2. 更新数据：读取编码器，计算位置差
  * 3. 估算数据：计算速度和预估位置
  * 4. 控制循环：根据模式执行PID/DCE控制
  * 5. 模式切换：处理模式变化
  * 6. 限幅处理：速度和电流限幅
  * 7. 运动规划：调用规划器计算软目标
  * 8. 状态检查：检测堵转和过载
  * 9. 更新状态：更新电机运行状态
  */
void Motor::CloseLoopControlTick() {
    // 1. 首次调用初始化
    if (InitFirstCall()) {
        return;
    }

    // 2. 更新编码器数据
    UpdateEncoderData();

    // 3. 估算速度和位置
    EstimateVelocityAndPosition();

    // 4. 执行控制循环
    ExecuteControlLoop();

    // 5. 处理模式切换
    HandleModeSwitch();

    // 6. 应用限幅
    ApplyLimits();

    // 7. 执行运动规划初始化
    ExecuteMotionPlanning();

    // 8. 更新软目标
    UpdateSoftGoals();

    // 9. 检查保护状态
    CheckProtectionStatus();

    // 10. 更新电机状态
    UpdateMotorState();
}

/**
  * @brief 首次调用初始化
  * @return true=首次调用需要返回，false=正常执行后续逻辑
  * @details 初始化位置变量，考虑编码器零点偏移
  */
bool Motor::InitFirstCall() {
    static bool isFirstCalled = true;
    if (!isFirstCalled) {
        return false;
    }

    int32_t angle;
    /**
     * 初始化位置计算
     * 考虑编码器零点偏移，确保初始位置正确
     */
    if (motionParams.encoderHomeOffset < MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS / 2) {
        // 偏移小于半圈，向后调整角度
        angle = encoder->angleData.rectifiedAngle >
                motionParams.encoderHomeOffset + MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS / 2 ?
                encoder->angleData.rectifiedAngle - MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS :
                encoder->angleData.rectifiedAngle;
    } else {
        // 偏移大于半圈，向前调整角度
        angle = encoder->angleData.rectifiedAngle <
                motionParams.encoderHomeOffset - MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS / 2 ?
                encoder->angleData.rectifiedAngle + MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS :
                encoder->angleData.rectifiedAngle;
    }

    // 初始化所有位置变量
    realLapPosition = angle;
    realLapPositionLast = angle;
    realPosition = angle;
    realPositionLast = angle;

    isFirstCalled = false;
    return true;
}

/**
  * @brief 更新编码器数据
  * @details 读取编码器角度，计算圈位置和累计位置（处理角度回绕）
  */
void Motor::UpdateEncoderData() {
    int32_t deltaLapPosition;

    // 读取编码器数据
    realLapPositionLast = realLapPosition;
    realLapPosition = encoder->angleData.rectifiedAngle;

    /**
     * 圈位置计算（处理角度回绕）
     * 当角度从359度跳到0度时，差值应该是+1而不是-359
     */
    deltaLapPosition = realLapPosition - realLapPositionLast;
    if (deltaLapPosition > MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS >> 1)
        deltaLapPosition -= MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
    else if (deltaLapPosition < -MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS >> 1)
        deltaLapPosition += MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;

    // 累计位置计算
    realPositionLast = realPosition;
    realPosition += deltaLapPosition;
}

/**
  * @brief 估算速度和位置
  * @details 使用低通滤波计算速度，进行前馈位置补偿
  */
void Motor::EstimateVelocityAndPosition() {
    /**
     * 速度估算（低通滤波）
     * 使用积分累加器提高精度，避免速度跳变
     * 公式：v = (Δpos * f + 31*v) / 32
     */
    estVelocityIntegral += (
            (realPosition - realPositionLast) * CONTROL_FREQUENCY
            + ((estVelocity << 5) - estVelocity)  // 低通滤波项
    );
    estVelocity = estVelocityIntegral >> 5;  // 除以32
    estVelocityIntegral -= (estVelocity << 5);

    // 位置预判（前馈补偿）
    estLeadPosition = CompensateAdvancedAngle(estVelocity);
    estPosition = realPosition + estLeadPosition;

    // 位置误差计算
    estError = softPosition - estPosition;
}

/**
  * @brief 执行控制循环
  * @details 根据当前模式执行PID/DCE控制或异常处理
  */
void Motor::ExecuteControlLoop() {
    if (isStalled || softDisable || !encoder->IsCalibrated()) {
        // 异常状态：清除积分、停止输出、进入休眠
        ClearIntegral();
        focPosition = 0;
        focCurrent = 0;
        driver->Sleep();
    } else if (softBrake) {
        // 刹车状态：清除积分、停止输出、刹车
        ClearIntegral();
        focPosition = 0;
        focCurrent = 0;
        driver->Brake();
    } else {
        // 正常控制模式
        switch (modeRunning) {
            case MODE_STEP_DIR:
                CalcDceToOutput(softPosition, softVelocity);
                break;
            case MODE_STOP:
                driver->Sleep();
                break;
            case MODE_COMMAND_Trajectory:
                CalcDceToOutput(softPosition, softVelocity);
                break;
            case MODE_COMMAND_CURRENT:
                CalcCurrentToOutput(softCurrent);
                break;
            case MODE_COMMAND_VELOCITY:
                CalcPidToOutput(softVelocity);
                break;
            case MODE_COMMAND_POSITION:
                CalcDceToOutput(softPosition, softVelocity);
                break;
            case MODE_PWM_CURRENT:
                CalcCurrentToOutput(softCurrent);
                break;
            case MODE_PWM_VELOCITY:
                CalcPidToOutput(softVelocity);
                break;
            case MODE_PWM_POSITION:
                CalcDceToOutput(softPosition, softVelocity);
                break;
            default:
                break;
        }
    }
}

/**
  * @brief 处理模式切换
  * @details 检测模式变化，标记需要生成新轨迹
  */
void Motor::HandleModeSwitch() {
    if (modeRunning != requestMode) {
        modeRunning = requestMode;
        softNewCurve = true;  // 标记需要生成新轨迹
    }
}

/**
  * @brief 应用限幅
  * @details 对速度和电流目标进行限幅处理
  */
void Motor::ApplyLimits() {
    // 速度限幅
    if (goalVelocity > motionParams.ratedVelocity)
        goalVelocity = motionParams.ratedVelocity;
    else if (goalVelocity < -motionParams.ratedVelocity)
        goalVelocity = -motionParams.ratedVelocity;

    // 电流限幅
    if (goalCurrent > motionParams.ratedCurrent)
        goalCurrent = motionParams.ratedCurrent;
    else if (goalCurrent < -motionParams.ratedCurrent)
        goalCurrent = -motionParams.ratedCurrent;
}

/**
  * @brief 执行运动规划初始化
  * @details 检测并初始化新轨迹规划任务
  */
void Motor::ExecuteMotionPlanning() {
    /**
     * 检测是否需要开始新轨迹
     * 当禁用或刹车状态切换时需要重置
     */
    if ((softDisable && !goalDisable) || (softBrake && !goalBrake)) {
        softNewCurve = true;
    }

    if (!softNewCurve) {
        return;
    }

    softNewCurve = false;
    ClearIntegral();       // 清除积分项
    ClearStallFlag();      // 清除堵转标志

    // 根据控制模式初始化对应的规划器
    switch (modeRunning) {
        case MODE_STOP:
            break;
        case MODE_COMMAND_POSITION:
        case MODE_PWM_POSITION:
            motionPlanner->positionTracker->NewTask(estPosition, estVelocity);
            break;
        case MODE_COMMAND_VELOCITY:
        case MODE_PWM_VELOCITY:
            motionPlanner->velocityTracker->NewTask(estVelocity);
            break;
        case MODE_COMMAND_CURRENT:
        case MODE_PWM_CURRENT:
            motionPlanner->currentTracker->NewTask(focCurrent);
            break;
        case MODE_COMMAND_Trajectory:
            motionPlanner->trajectoryTracker->NewTask(estPosition, estVelocity);
            break;
        case MODE_STEP_DIR:
            motionPlanner->positionInterpolator->NewTask(estPosition, estVelocity);
            goalPosition = estPosition;  // step/dir使用增量位置
            break;
        default:
            break;
    }
}

/**
  * @brief 更新软目标
  * @details 调用对应规划器计算平滑目标值
  */
void Motor::UpdateSoftGoals() {
    /**
     * 调用对应的规划器计算软目标
     * 软目标用于平滑过渡和加减速规划
     */
    switch (modeRunning) {
        case MODE_STOP:
            break;
        case MODE_COMMAND_POSITION:
        case MODE_PWM_POSITION:
            motionPlanner->positionTracker->CalcSoftGoal(goalPosition, motionParams.ratedVelocity);
            softPosition = motionPlanner->positionTracker->go_location;
            softVelocity = motionPlanner->positionTracker->go_velocity;
            break;
        case MODE_COMMAND_VELOCITY:
        case MODE_PWM_VELOCITY:
            motionPlanner->velocityTracker->CalcSoftGoal(goalVelocity);
            softVelocity = motionPlanner->velocityTracker->goVelocity;
            break;
        case MODE_COMMAND_CURRENT:
        case MODE_PWM_CURRENT:
            motionPlanner->currentTracker->CalcSoftGoal(goalCurrent);
            softCurrent = motionPlanner->currentTracker->goCurrent;
            break;
        case MODE_COMMAND_Trajectory:
            motionPlanner->trajectoryTracker->CalcSoftGoal(goalPosition, goalVelocity);
            softPosition = motionPlanner->trajectoryTracker->goPosition;
            softVelocity = motionPlanner->trajectoryTracker->goVelocity;
            break;
        case MODE_STEP_DIR:
            motionPlanner->positionInterpolator->CalcSoftGoal(goalPosition);
            softPosition = motionPlanner->positionInterpolator->goPosition;
            softVelocity = motionPlanner->positionInterpolator->goVelocity;
            break;
        default:
            break;
    }

    // 更新软状态
    softDisable = goalDisable;
    softBrake = goalBrake;
}

/**
  * @brief 检查保护状态
  * @details 检测堵转和过载状态
  */
void Motor::CheckProtectionStatus() {
    int32_t current = abs(focCurrent);

    // ========== 堵转检测 ==========
    if (controllerConfig.stallProtectSwitch) {
        if (
                // 电流模式
                ((modeRunning == MODE_COMMAND_CURRENT || modeRunning == MODE_PWM_CURRENT) && (current != 0))
                ||
                // 其他模式
                current == motionParams.ratedCurrent) {
            /**
             * 检测条件：速度低于额定速度的1/5且持续1秒
             * 说明：电流满载但速度很低，表示电机被堵转
             */
            if (abs(estVelocity) < MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS / 5) {
                if (stalledTime >= 1000 * 1000)  // 1秒
                    isStalled = true;
                else
                    stalledTime += CONTROL_PERIOD;
            }
        } else {
            // 注意：只能手动清除堵转标志
            stalledTime = 0;
        }
    }

    // ========== 过载检测 ==========
    if ((modeRunning != MODE_COMMAND_CURRENT) &&
        (modeRunning != MODE_PWM_CURRENT) &&
        (current == motionParams.ratedCurrent)) {
        /**
         * 检测条件：非电流模式下电流满载持续1秒
         * 注意：过载标志会在释放后自动清除
         */
        if (overloadTime >= 1000 * 1000)  // 1秒
            overloadFlag = true;
        else
            overloadTime += CONTROL_PERIOD;
    } else {
        overloadTime = 0;
        overloadFlag = false;
    }
}

/**
  * @brief 更新电机状态
  * @details 根据当前条件更新电机运行状态
  */
void Motor::UpdateMotorState() {
    // 根据当前情况更新电机状态
    if (!encoder->IsCalibrated())
        state = STATE_NO_CALIB;        // 未校准
    else if (modeRunning == MODE_STOP)
        state = STATE_STOP;            // 停止
    else if (isStalled)
        state = STATE_STALL;          // 堵转
    else if (overloadFlag)
        state = STATE_OVERLOAD;       // 过载
    else {
        // 检查是否完成目标
        if (modeRunning == MODE_COMMAND_POSITION) {
            if ((softPosition == goalPosition) && (softVelocity == 0))
                state = STATE_FINISH;  // 位置到达且停止
            else
                state = STATE_RUNNING; // 运动中
        } else if (modeRunning == MODE_COMMAND_VELOCITY) {
            if (softVelocity == goalVelocity)
                state = STATE_FINISH;  // 速度到达
            else
                state = STATE_RUNNING;
        } else if (modeRunning == MODE_COMMAND_CURRENT) {
            if (softCurrent == goalCurrent)
                state = STATE_FINISH;  // 电流到达
            else
                state = STATE_RUNNING;
        } else {
            state = STATE_FINISH;
        }
    }
}

/**
  * @brief 计算电流输出（FOC矢量）
  * @param current 目标电流值
  * @details 根据目标电流计算FOC矢量角度，设置驱动器输出
  *
  * FOC控制原理：
  * - 正电流：超前90度（助力运动）
  * - 负电流：滞后90度（反向助力）
  * - 零电流：停在当前位置
  */
void Motor::CalcCurrentToOutput(int32_t current) {
    focCurrent = current;

    // 根据电流方向设置FOC位置（电角度）
    if (focCurrent > 0)
        focPosition = estPosition + SOFT_DIVIDE_NUM; // 超前90度
    else if (focCurrent < 0)
        focPosition = estPosition - SOFT_DIVIDE_NUM; // 滞后90度
    else
        focPosition = estPosition;  // 零电流

    // 输出到驱动器
    driver->SetFocCurrentVector(focPosition, focCurrent);
}

/**
  * @brief PID速度控制器
  * @param _speed 目标速度
  * @details 使用PID控制器计算电流输出，实现速度闭环
  *
  * PID公式：output = (kp*e + ki*∫e + kd*de/dt) / 1024
  * 使用1024作为缩放因子，避免浮点运算
  */
void Motor::CalcPidToOutput(int32_t _speed) {
    // ========== 比例项 ==========
    controllerConfig.pid.vErrorLast = controllerConfig.pid.vError;
    controllerConfig.pid.vError = _speed - estVelocity;

    // 误差限幅，防止积分饱和
    if (controllerConfig.pid.vError > (1024 * 1024))
        controllerConfig.pid.vError = (1024 * 1024);
    if (controllerConfig.pid.vError < (-1024 * 1024))
        controllerConfig.pid.vError = (-1024 * 1024);

    controllerConfig.pid.outputKp = ((controllerConfig.pid.kp) * (controllerConfig.pid.vError));

    // ========== 积分项 ==========
    controllerConfig.pid.integralRound += (controllerConfig.pid.ki * controllerConfig.pid.vError);
    controllerConfig.pid.integralRemainder = controllerConfig.pid.integralRound >> 10;
    controllerConfig.pid.integralRound -= (controllerConfig.pid.integralRemainder << 10);
    controllerConfig.pid.outputKi += controllerConfig.pid.integralRemainder;

    // 积分限幅（额定电流 * 1024）
    if (controllerConfig.pid.outputKi > motionParams.ratedCurrent << 10)
        controllerConfig.pid.outputKi = motionParams.ratedCurrent << 10;
    else if (controllerConfig.pid.outputKi < -(motionParams.ratedCurrent << 10))
        controllerConfig.pid.outputKi = -(motionParams.ratedCurrent << 10);

    // ========== 微分项 ==========
    controllerConfig.pid.outputKd = controllerConfig.pid.kd *
                                   (controllerConfig.pid.vError - controllerConfig.pid.vErrorLast);

    // ========== 总输出 ==========
    controllerConfig.pid.output = (controllerConfig.pid.outputKp +
                                   controllerConfig.pid.outputKi +
                                   controllerConfig.pid.outputKd) >> 10;  // 除以1024

    // 输出限幅
    if (controllerConfig.pid.output > motionParams.ratedCurrent)
        controllerConfig.pid.output = motionParams.ratedCurrent;
    else if (controllerConfig.pid.output < -motionParams.ratedCurrent)
        controllerConfig.pid.output = -motionParams.ratedCurrent;

    // 计算电流输出
    CalcCurrentToOutput(controllerConfig.pid.output);
}

/**
  * @brief DCE位置控制器（位置+速度串级）
  * @param _location 目标位置
  * @param _speed 目标速度
  * @details 使用位置环和速度环的串级控制，实现精确的位置控制
  *
  * 控制结构：
  * - 位置环：P控制，计算速度目标
  * - 速度环：PI控制，计算电流输出
  */
void Motor::CalcDceToOutput(int32_t _location, int32_t _speed) {
    // ========== 位置环 ==========
    controllerConfig.dce.pError = _location - estPosition;
    // 限幅位置误差（1/16圈 = 51200/16）
    if (controllerConfig.dce.pError > (3200))
        controllerConfig.dce.pError = (3200);
    if (controllerConfig.dce.pError < (-3200))
        controllerConfig.dce.pError = (-3200);

    // ========== 速度环 ==========
    controllerConfig.dce.vError = (_speed - estVelocity) >> 7;  // 除以128
    // 限幅速度误差
    if (controllerConfig.dce.vError > (4000))
        controllerConfig.dce.vError = (4000);
    if (controllerConfig.dce.vError < (-4000))
        controllerConfig.dce.vError = (-4000);

    // ========== P项 ==========
    controllerConfig.dce.outputKp = controllerConfig.dce.kp * controllerConfig.dce.pError;

    // ========== I项（位置误差+速度误差） ==========
    controllerConfig.dce.integralRound +=
            (controllerConfig.dce.ki * controllerConfig.dce.pError +
             controllerConfig.dce.kv * controllerConfig.dce.vError);
    controllerConfig.dce.integralRemainder = controllerConfig.dce.integralRound >> 7;
    controllerConfig.dce.integralRound -= (controllerConfig.dce.integralRemainder << 7);
    controllerConfig.dce.outputKi += controllerConfig.dce.integralRemainder;

    // I项限幅
    if (controllerConfig.dce.outputKi > motionParams.ratedCurrent << 10)
        controllerConfig.dce.outputKi = motionParams.ratedCurrent << 10;
    else if (controllerConfig.dce.outputKi < -(motionParams.ratedCurrent << 10))
        controllerConfig.dce.outputKi = -(motionParams.ratedCurrent << 10);

    // ========== D项 ==========
    controllerConfig.dce.outputKd = controllerConfig.dce.kd * controllerConfig.dce.vError;

    // ========== 总输出 ==========
    controllerConfig.dce.output = (controllerConfig.dce.outputKp +
                                   controllerConfig.dce.outputKi +
                                   controllerConfig.dce.outputKd) >> 10;

    // 输出限幅
    if (controllerConfig.dce.output > motionParams.ratedCurrent)
        controllerConfig.dce.output = motionParams.ratedCurrent;
    else if (controllerConfig.dce.output < -motionParams.ratedCurrent)
        controllerConfig.dce.output = -motionParams.ratedCurrent;

    // 计算电流输出
    CalcCurrentToOutput(controllerConfig.dce.output);
}

/**
  * @brief 设置控制模式
  * @param _mode 请求的控制模式
  * @details 设置电机控制模式，模式切换在下一次Tick中生效
  */
void Motor::SetCtrlMode(Mode_t _mode) {
    requestMode = _mode;
}

/**
  * @brief 添加轨迹设定点
  * @param _pos 目标位置
  * @param _vel 目标速度
  * @details 同时设置位置和速度目标（轨迹模式）
  */
void Motor::AddTrajectorySetPoint(int32_t _pos, int32_t _vel) {
    SetPositionSetPoint(_pos);
    SetVelocitySetPoint(_vel);
}

/**
  * @brief 设置位置目标
  * @param _pos 目标位置（绝对位置）
  * @details 设置目标位置，会加上编码器零点偏移
  */
void Motor::SetPositionSetPoint(int32_t _pos) {
    goalPosition = _pos + motionParams.encoderHomeOffset;
}

/**
  * @brief 设置带时间的定位目标
  * @param _pos 目标位置
  * @param _time 运动时间（秒）
  * @return 是否可以满足时间要求
  * @details 根据指定时间计算最大可达速度，生成梯形速度曲线
  *
  * 运动学分析：
  * - 梯形曲线：先加速后匀速再减速
  * - 时间固定时，最大速度由位移决定
  */
bool Motor::SetPositionSetPointWithTime(int32_t _pos, float _time) {
    int32_t deltaPos = abs(_pos - realPosition + motionParams.encoderHomeOffset);

    /**
     * 计算最小时间：
     * T² * a / 4 >= |Δpos|
     * 其中 T=时间，a=加速度
     */
    float pMax = (float) motionParams.ratedVelocityAcc * _time * _time / 4;
    if ((float) deltaPos > pMax) {
        // 时间不够用，使用最大速度
        motionParams.ratedVelocity = 30 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
        SetPositionSetPoint(_pos);
        return false;
    } else {
        // 计算满足时间要求的最大速度
        float vMax = _time * (float) motionParams.ratedVelocityAcc;
        vMax -= (float) motionParams.ratedVelocityAcc *
                (sqrtf(_time * _time - 4 * (float) deltaPos /
                       (float) motionParams.ratedVelocityAcc));
        vMax /= 2;

        motionParams.ratedVelocity = (int32_t) vMax;
        SetPositionSetPoint(_pos);
        return true;
    }
}

/**
  * @brief 设置速度目标
  * @param _vel 目标速度（带限幅）
  * @details 设置速度目标，会限制在额定速度范围内
  */
void Motor::SetVelocitySetPoint(int32_t _vel) {
    if ((_vel >= -motionParams.ratedVelocity) &&
        (_vel <= motionParams.ratedVelocity)) {
        goalVelocity = _vel;
    }
}

/**
  * @brief 获取当前位置
  * @param _isLap true=返回圈位置，false=返回累计位置
  * @return 位置值（圈或累计位置）
  */
float Motor::GetPosition(bool _isLap) {
    return _isLap ?
           // 圈位置：相对于零点的圈数
           (float) (realLapPosition - motionParams.encoderHomeOffset) /
           (float) (MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS)
                  :
           // 累计位置：多圈累计的位置
           (float) (realPosition - motionParams.encoderHomeOffset) /
           (float) (MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
}

/**
  * @brief 获取当前速度
  * @return 速度值（圈/秒）
  */
float Motor::GetVelocity() {
    return (float) estVelocity / (float) MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
}

/**
  * @brief 获取FOC电流
  * @return FOC电流值（安培）
  */
float Motor::GetFocCurrent() {
    return (float) focCurrent / 1000.f;
}

/**
  * @brief 设置电流目标
  * @param _cur 目标电流（带限幅）
  * @details 设置电流目标，限制在额定电流范围内
  */
void Motor::SetCurrentSetPoint(int32_t _cur) {
    if (_cur > motionParams.ratedCurrent)
        goalCurrent = motionParams.ratedCurrent;
    else if (_cur < -motionParams.ratedCurrent)
        goalCurrent = -motionParams.ratedCurrent;
    else
        goalCurrent = _cur;
}

/**
  * @brief 设置电机禁用
  * @param _disable true=禁用，false=启用
  */
void Motor::SetDisable(bool _disable) {
    goalDisable = _disable;
}

/**
  * @brief 设置刹车
  * @param _brake true=刹车，false=释放
  */
void Motor::SetBrake(bool _brake) {
    goalBrake = _brake;
}

/**
  * @brief 清除堵转标志
  * @details 重置堵转计时器和标志，允许电机重新运行
  */
void Motor::ClearStallFlag() {
    stalledTime = 0;
    isStalled = false;
}

/**
  * @brief 补偿超前角
  * @param _vel 当前速度
  * @return 补偿角度
  * @details 根据电机特性表计算不同速度下的超前角
  *
  * 说明：此代码针对DPS系列传感器，不同传感器需要重新测量
  * 补偿目的：补偿机械滞后，使电机运动更准确
  */
int32_t Motor::CompensateAdvancedAngle(int32_t _vel) {
    int32_t compensate;

    // 负向速度（速度值减小）
    if (_vel < 0) {
        if (_vel > -100000)
            compensate = 0;
        else if (_vel > -1300000)
            compensate = (((_vel + 100000) * 262) >> 20) - 0;
        else if (_vel > -2200000)
            compensate = (((_vel + 1300000) * 105) >> 20) - 300;
        else
            compensate = (((_vel + 2200000) * 52) >> 20) - 390;

        if (compensate < -430)
            compensate = -430;
    }
        // 正向速度（速度值增大）
    else {
        if (_vel < 100000)
            compensate = 0;
        else if (_vel < 1300000)
            compensate = (((_vel - 100000) * 262) >> 20) + 0;
        else if (_vel < 2200000)
            compensate = (((_vel - 1300000) * 105) >> 20) + 300;
        else
            compensate = (((_vel - 2200000) * 52) >> 20) + 390;

        if (compensate > 430)
            compensate = 430;
    }

    return compensate;
}

/**
  * @brief 初始化电机
  * @details 初始化所有变量为默认值，设置初始模式为停止
  */
void Motor::Init() {
    // 设置默认模式
    requestMode = MODE_STOP;
    modeRunning = MODE_STOP;
    state = STATE_STOP;

    // 初始化位置变量
    realLapPosition = 0;
    realLapPositionLast = 0;
    realPosition = 0;
    realPositionLast = 0;

    // 初始化估算变量
    estVelocityIntegral = 0;
    estVelocity = 0;
    estLeadPosition = 0;
    estPosition = 0;
    estError = 0;

    // 初始化目标变量
    goalPosition = motionParams.encoderHomeOffset;
    goalVelocity = 0;
    goalCurrent = 0;
    goalDisable = false;
    goalBrake = false;

    // 初始化软变量
    softPosition = 0;
    softVelocity = 0;
    softCurrent = 0;
    softDisable = false;
    softBrake = false;
    softNewCurve = false;

    // 初始化FOC变量
    focPosition = 0;
    focCurrent = 0;

    // 初始化保护变量
    stalledTime = 0;
    isStalled = false;
    overloadTime = 0;
    overloadFlag = false;

    // 初始化PID参数
    controllerConfig.pid.vError = 0;
    controllerConfig.pid.vErrorLast = 0;
    controllerConfig.pid.outputKp = 0;
    controllerConfig.pid.outputKi = 0;
    controllerConfig.pid.outputKd = 0;
    controllerConfig.pid.integralRound = 0;
    controllerConfig.pid.integralRemainder = 0;
    controllerConfig.pid.output = 0;

    // 初始化DCE参数
    controllerConfig.dce.pError = 0;
    controllerConfig.dce.vError = 0;
    controllerConfig.dce.outputKp = 0;
    controllerConfig.dce.outputKi = 0;
    controllerConfig.dce.outputKd = 0;
    controllerConfig.dce.integralRound = 0;
    controllerConfig.dce.integralRemainder = 0;
    controllerConfig.dce.output = 0;
}

/**
  * @brief 应用当前位置为零点偏移
  * @details 将当前位置设为原点，重新计算零点偏移
  */
void Motor::ApplyPosAsHomeOffset() {
    motionParams.encoderHomeOffset = realPosition % MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
}

/**
  * @brief 绑定编码器
  * @param _encoder 编码器对象指针
  */
void Motor::AttachEncoder(EncoderBase *_encoder) {
    encoder = _encoder;
}

/**
  * @brief 绑定驱动器
  * @param _driver 驱动器对象指针
  */
void Motor::AttachDriver(DriverBase *_driver) {
    driver = _driver;
}

/**
  * @brief 绑定运动规划器
  * @param _planner 运动规划器对象指针
  */
void Motor::AttachPlanner(MotionPlanner *_planner) {
    motionPlanner = _planner;
}

/**
  * @brief 清除积分项
  * @details 清除PID和DCE控制器的所有积分累加值
  *          用于模式切换或异常状态时重置控制器
  */
void Motor::ClearIntegral() {
    // 清除PID积分
    controllerConfig.pid.integralRound = 0;
    controllerConfig.pid.integralRemainder = 0;
    controllerConfig.pid.outputKi = 0;

    // 清除DCE积分
    controllerConfig.dce.integralRound = 0;
    controllerConfig.dce.integralRemainder = 0;
    controllerConfig.dce.outputKi = 0;
}

void Motor::Tick20kHz() {
    // 1.Encoder data Update
    encoder->UpdateAngle();

    // 2.Motor Control Update
    CloseLoopControlTick();
}