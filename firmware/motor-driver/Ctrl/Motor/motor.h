/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机控制类头文件
  * @details 实现电机的高层控制逻辑，包括位置、速度、电流控制
  *          支持多种控制模式：位置模式、速度模式、电流模式、轨迹模式等
  *          集成PID/DCE控制器和运动规划器
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_MOTOR_H
#define STEPPER_MOTOR_DRIVER_MOTOR_H

#include "motion_planner.h"
#include "driver_base.h"
#include "encoder_base.h"

/**
  * @brief PID控制器数据结构
  * @details 用于速度闭环控制的PID控制器
  */
typedef struct {
    bool kpValid, kiValid, kdValid;  /**< PID参数有效性标志 */
    int32_t kp, ki, kd;               /**< PID比例、积分、微分系数 */
    int32_t vError, vErrorLast;        /**< 当前速度误差、上次速度误差 */
    int32_t outputKp, outputKi, outputKd;  /**< PID各分量输出 */
    int32_t integralRound;            /**< 积分累积值（高频） */
    int32_t integralRemainder;        /**< 积分余数（低频） */
    int32_t output;                   /**< PID总输出 */
} PID_t;

/**
  * @brief DCE控制器数据结构（位置+速度控制器）
  * @details 用于位置闭环控制的串级控制器，包含位置环和速度环
  */
typedef struct {
    int32_t kp, kv, ki, kd;          /**< 位置P、速度P、积分、微分系数 */
    int32_t pError, vError;           /**< 位置误差、速度误差 */
    int32_t outputKp, outputKi, outputKd;  /**< DCE各分量输出 */
    int32_t integralRound;            /**< 积分累积值（高频） */
    int32_t integralRemainder;        /**< 积分余数（低频） */
    int32_t output;                   /**< DCE总输出 */
} DCE_t;

/**
  * @brief 控制器配置结构
  * @details 包含PID和DCE控制器的配置参数
  */
typedef struct {
    PID_t pid;        /**< PID控制器配置 */
    DCE_t dce;        /**< DCE控制器配置 */
    bool stallProtectSwitch;  /**< 堵转保护开关 */
} ControllerConfig_t;

/**
  * @brief 电机控制模式枚举
  * @details 定义电机支持的所有控制模式
  */
typedef enum {
    MODE_STOP,              /**< 停止模式 */
    MODE_COMMAND_POSITION,  /**< 指令位置模式（闭环） */
    MODE_COMMAND_VELOCITY,  /**< 指令速度模式（闭环） */
    MODE_COMMAND_CURRENT,   /**< 指令电流模式（闭环） */
    MODE_COMMAND_Trajectory, /**< 轨迹模式（闭环） */
    MODE_PWM_POSITION,       /**< PWM位置模式（开环） */
    MODE_PWM_VELOCITY,      /**< PWM速度模式（开环） */
    MODE_PWM_CURRENT,       /**< PWM电流模式（开环） */
    MODE_STEP_DIR,          /**< 步进/方向模式 */
} Mode_t;

/**
  * @brief 电机状态枚举
  * @details 表示电机的当前运行状态
  */
typedef enum {
    STATE_STOP,      /**< 停止状态 */
    STATE_FINISH,    /**< 任务完成状态 */
    STATE_RUNNING,   /**< 运行中状态 */
    STATE_OVERLOAD,  /**< 过载状态 */
    STATE_STALL,     /**< 堵转状态 */
    STATE_NO_CALIB   /**< 未校准状态 */
} State_t;

/**
  * @class Motor
  * @brief 电机控制主类
  * @details 实现电机的各种控制模式，管理编码器、驱动器和运动规划器
  *          提供高层的控制接口，处理闭环控制逻辑
  *
  * 主要功能：
  * - 支持多种控制模式（位置、速度、电流、轨迹）
  * - 集成PID和DCE控制器
  * - 堵转和过载保护
  * - 位置积分和速度估算
  * - FOC（磁场定向控制）电流矢量计算
  */
class Motor{
public:
    ControllerConfig_t controllerConfig;  /**< 控制器配置 */
    MotionParameters_t motionParams;      /**< 运动参数 */
    MotionPlanner *motionPlanner = nullptr;  /**< 运动规划器指针 */
    EncoderBase *encoder = nullptr;       /**< 编码器指针 */
    DriverBase *driver = nullptr;         /**< 驱动器指针 */
    Mode_t requestMode;                   /**< 请求的控制模式 */
    Mode_t modeRunning;                   /**< 当前运行的控制模式 */
    State_t state = STATE_STOP;           /**< 电机当前状态 */
    bool isStalled = false;               /**< 堵转标志 */

    /**
     * @brief 初始化电机
     * @details 初始化电机控制器，配置默认参数
     */
    void Init();

    /**
     * @brief 设置控制器模式
     * @param _mode 要设置的模式（见Mode_t枚举）
     */
    void SetCtrlMode(Mode_t _mode);

    /**
     * @brief 设置电流设定点
     * @param _cur 目标电流值（单位：mA）
     */
    void SetCurrentSetPoint(int32_t _cur);

    /**
     * @brief 设置速度设定点
     * @param _vel 目标速度值（单位：细分步/秒）
     */
    void SetVelocitySetPoint(int32_t _vel);

    /**
     * @brief 设置位置设定点
     * @param _pos 目标位置值（单位：细分步）
     */
    void SetPositionSetPoint(int32_t _pos);

    /**
     * @brief 设置带时间的定位目标
     * @param _pos 目标位置
     * @param _time 运动时间
     * @return 是否可以在指定时间内到达
     * @details 根据指定时间自动规划速度限制
     */
    bool SetPositionSetPointWithTime(int32_t _pos, float _time);

    /**
     * @brief 获取当前位置
     * @param _isLap 是否返回圈位置（true）或累计位置（false）
     * @return 位置值（圈或累计）
     */
    float GetPosition(bool _isLap = false);

    /**
     * @brief 获取当前速度
     * @return 速度值（圈/秒）
     */
    float GetVelocity();

    /**
     * @brief 获取FOC电流值
     * @return FOC电流值（安培）
     */
    float GetFocCurrent();

    /**
     * @brief 添加轨迹设定点
     * @param _pos 目标位置
     * @param _vel 目标速度
     * @details 同时设置位置和速度目标
     */
    void AddTrajectorySetPoint(int32_t _pos, int32_t _vel);

    /**
     * @brief 设置电机禁用
     * @param _disable true=禁用，false=启用
     */
    void SetDisable(bool _disable);

    /**
     * @brief 设置刹车
     * @param _brake true=刹车，false=释放
     */
    void SetBrake(bool _brake);

    /**
     * @brief 将当前位置应用为原点偏移
     * @details 将当前位置设为零点，重新计算原点偏移
     */
    void ApplyPosAsHomeOffset();

    /**
     * @brief 清除堵转标志
     * @details 手动清除堵转状态，允许电机重新运行
     */
    void ClearStallFlag();

    /**
     * @brief 20kHz控制周期主循环
     * @details 在定时器中断中调用，执行所有控制逻辑
     *          包括：位置更新、速度估算、控制器计算、状态更新
     */
    void Tick20kHz();

    /**
     * @brief 绑定编码器
     * @param _encoder 编码器对象指针
     */
    void AttachEncoder(EncoderBase *_encoder);

    /**
     * @brief 绑定驱动器
     * @param _driver 驱动器对象指针
     */
    void AttachDriver(DriverBase *_driver);

    /**
     * @brief 绑定运动规划器
     * @param _planner 运动规划器对象指针
     */
    void AttachPlanner(MotionPlanner *_planner);

private:
    // ========== 位置和速度估算变量 ==========
    int32_t realLapPosition{};      /**< 当前圈位置（0~一圈细分步数） */
    int32_t realLapPositionLast{};   /**< 上次圈位置 */
    int32_t realPosition{};          /**< 累计位置（多圈） */
    int32_t realPositionLast{};      /**< 上次累计位置 */
    int32_t estVelocity{};           /**< 估算速度 */
    int32_t estVelocityIntegral{};   /**< 速度积分累加器 */
    int32_t estLeadPosition{};       /**< 预估前馈位置补偿 */
    int32_t estPosition{};           /**< 估算位置 */
    int32_t estError{};              /**< 位置误差 */
    int32_t focCurrent{};            /**< FOC目标电流 */
    int32_t goalPosition{};          /**< 目标位置（指令） */
    int32_t goalVelocity{};          /**< 目标速度（指令） */
    int32_t goalCurrent{};           /**< 目标电流（指令） */
    bool goalDisable{};              /**< 目标禁用状态 */
    bool goalBrake{};                /**< 目标刹车状态 */
    int32_t softPosition{};          /**< 软位置（规划输出） */
    int32_t softVelocity{};          /**< 软速度（规划输出） */
    int32_t softCurrent{};          /**< 软电流（规划输出） */
    bool softDisable{};              /**< 软禁用状态 */
    bool softBrake{};               /**< 软刹车状态 */
    bool softNewCurve{};            /**< 新曲线标志 */
    int32_t focPosition{};           /**< FOC位置（电角度） */
    uint32_t stalledTime{};         /**< 堵转计时 */
    uint32_t overloadTime{};         /**< 过载计时 */
    bool overloadFlag{};             /**< 过载标志 */

    // ========== 私有方法 ==========
    /**
     * @brief 计算电流输出
     * @param current 目标电流
     * @details 根据电流计算FOC矢量，直接输出到驱动器
     */
    void CalcCurrentToOutput(int32_t current);

    /**
     * @brief 计算PID输出
     * @param _speed 目标速度
     * @details 使用PID控制器计算电流输出
     */
    void CalcPidToOutput(int32_t _speed);

    /**
     * @brief 计算DCE输出
     * @param _location 目标位置
     * @param _speed 目标速度
     * @details 使用位置+速度串级控制器计算电流输出
     */
    void CalcDceToOutput(int32_t _location, int32_t _speed);

    /**
     * @brief 清除积分项
     * @details 清除PID和DCE控制器的积分累加值
     */
    void ClearIntegral();

    /**
     * @brief 补偿超前角
     * @param _vel 当前速度
     * @return 补偿角度
     * @details 根据速度计算位置预判值，补偿机械滞后
     */
    static int32_t CompensateAdvancedAngle(int32_t _vel);

    /**
     * @brief 闭环控制主函数
     * @details 执行完整的闭环控制流程
     */
    void CloseLoopControlTick();

    // ========== 子函数（重构后的模块） ==========
    /**
     * @brief 首次调用初始化
     * @return true=首次调用需要返回，false=正常执行后续逻辑
     */
    bool InitFirstCall();

    /**
     * @brief 更新编码器数据
     * @details 读取编码器角度，计算圈位置和累计位置
     */
    void UpdateEncoderData();

    /**
     * @brief 估算速度和位置
     * @details 使用低通滤波计算速度，进行前馈位置补偿
     */
    void EstimateVelocityAndPosition();

    /**
     * @brief 执行控制循环
     * @details 根据当前模式执行PID/DCE控制或异常处理
     */
    void ExecuteControlLoop();

    /**
     * @brief 处理模式切换
     * @details 检测模式变化，标记需要生成新轨迹
     */
    void HandleModeSwitch();

    /**
     * @brief 应用限幅
     * @details 对速度和电流目标进行限幅处理
     */
    void ApplyLimits();

    /**
     * @brief 执行运动规划初始化
     * @details 检测并初始化新轨迹规划任务
     */
    void ExecuteMotionPlanning();

    /**
     * @brief 更新软目标
     * @details 调用对应规划器计算平滑目标值
     */
    void UpdateSoftGoals();

    /**
     * @brief 检查保护状态
     * @details 检测堵转和过载状态
     */
    void CheckProtectionStatus();

    /**
     * @brief 更新电机状态
     * @details 根据当前条件更新电机运行状态
     */
    void UpdateMotorState();
};

#endif //STEPPER_MOTOR_DRIVER_MOTOR_H