/**
 * @file main.cpp
 * @brief 步进电机驱动板主程序入口
 * @details 包含电机初始化、事件回调、主循环等核心逻辑
 */

#include "common_inc.h"
#include "configurations.h"
#include "retarget.h"
#include "tim.h"
#include "adc.h"

/* 组件定义 ------------------------------------------------------------------*/

/* 时序常量 */
#define TIM1_TICK_MS              10      // TIM1 中断周期 (毫秒)，对应100Hz
#define TEMP_COLLECT_INTERVAL     1000    // 温度采集间隔计数 (1000 * 10ms = 10秒)

// 全局板卡配置对象
BoardConfig_t boardConfig;
static volatile bool g_tempSampleDue = false;

/* 控制追踪器实例化 -----------------------------------------------------------*/
// 电流追踪器 - 用于电流环控制
CurrentTracker currentTracker = CurrentTracker();
// 速度追踪器 - 用于速度环控制
VelocityTracker velocityTracker = VelocityTracker();
// 位置追踪器 - 用于位置环控制
PositionTracker positionTracker = PositionTracker();
// 位置插值器 - 用于平滑位置过渡
PositionInterpolator positionInterpolator = PositionInterpolator();
// 轨迹追踪器 - 用于轨迹规划
TrajectoryTracker trajectoryTracker = TrajectoryTracker();
// 运动规划器 - 整合所有追踪器
MotionPlanner motionPlanner = MotionPlanner(
        &currentTracker,
        &velocityTracker,
        &positionTracker,
        &positionInterpolator,
        &trajectoryTracker
);

/* 核心组件实例化 -------------------------------------------------------------*/
Motor motor = Motor();                           // 电机控制核心对象
EncoderCalibrator encoderCalibrator = EncoderCalibrator(&motor);  // 编码器校准器

TB67H450 tb67H450 = TB67H450();   // TB67H450 电机驱动器
MT6816 mt6816 = MT6816();         // MT6816 磁编码器

Button button1(1, 1000), button2(2, 3000);  // 按钮对象 (按钮ID, 长按阈值ms)
void OnButton1Event(ButtonEvent _event);     // 按钮1事件回调声明
void OnButton2Event(ButtonEvent _event);     // 按钮2事件回调声明
Led statusLed;                              // 状态LED

/* 主程序入口 ----------------------------------------------------------------*/
void Main()
{
    printf("Hello world!!\r\n");

    uint16_t defaultNodeID = 0;
    // 通过硬件拨码开关读取节点ID
    // ID0 -> PA8 -> Switch 4
    // ID1 -> PA9 -> Switch 3
    // ID2 -> PA10 -> Switch 2
    uint16_t nodeID = !HAL_GPIO_ReadPin(GPIOA, ID0_Pin);
    nodeID |= !HAL_GPIO_ReadPin(GPIOA, ID1_Pin) << 1;
    nodeID |= !HAL_GPIO_ReadPin(GPIOA, ID2_Pin) << 2;
    defaultNodeID = nodeID;
    printf("NodeID: %hu\r\n", defaultNodeID);

    /*---------- 应用 EEPROM 设置 ----------*/
    // 设置优先级: EEPROM > Motor.h 默认值
    EEPROM eeprom;
    eeprom.get(0, boardConfig);
    if (boardConfig.configStatus != CONFIG_OK) // 使用默认设置
    {
        // 初始化默认配置参数
        boardConfig = BoardConfig_t{
                .configStatus = CONFIG_OK,           // 配置状态正常
                .encoderHomeOffset = 0,              // 编码器零点偏移
                .defaultMode = MODE_COMMAND_POSITION, // 默认位置模式
                .currentLimit = 1 * 1000,            // 电流限制 (mA)
                .velocityLimit = 30 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS, // 速度限制 (r/s)
                .velocityAcc = 100 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS,   // 加速度 (r/s^2)
                .calibrationCurrent=2000,            // 校准电流 (mA)
                .dce_kp = 200,                       // DCE控制器比例系数
                .dce_kv = 80,                        // DCE控制器速度系数
                .dce_ki = 300,                       // DCE控制器积分系数
                .dce_kd = 250,                       // DCE控制器微分系数
                .motorTemperature = 0.0,             // 电机温度
                .enableMotorOnBoot=false,            // 启动时使能电机
                .enableStallProtect=false,           // 启用堵转保护
                .enableTempWatch=true                // 启用温度监控
        };
        eeprom.put(0, boardConfig);  // 保存默认配置到EEPROM
    }
    
    // 将配置应用到电机参数
    boardConfig.canNodeId = defaultNodeID;
    motor.motionParams.encoderHomeOffset = boardConfig.encoderHomeOffset;
    motor.motionParams.ratedCurrent = boardConfig.currentLimit;
    motor.motionParams.ratedVelocity = boardConfig.velocityLimit;
    motor.motionParams.ratedVelocityAcc = boardConfig.velocityAcc;
    motor.motionParams.caliCurrent = boardConfig.calibrationCurrent;
    printf("[DEBUG] main.cpp: caliCurrent = %ld mA, calibrationCurrent = %d\r\n", 
           motor.motionParams.caliCurrent, boardConfig.calibrationCurrent);

    // 配置控制器参数
    motor.controllerConfig.pid.kp = 5;       // PID比例系数
    motor.controllerConfig.pid.ki = 30;      // PID积分系数
    motor.controllerConfig.pid.kd = 0;       // PID微分系数
    motor.controllerConfig.pid.outputKp = 1000; // PID输出系数
    motor.controllerConfig.dce.kp = boardConfig.dce_kp; // DCE参数从配置读取
    motor.controllerConfig.dce.kv = boardConfig.dce_kv;
    motor.controllerConfig.dce.ki = boardConfig.dce_ki;
    motor.controllerConfig.dce.kd = boardConfig.dce_kd;
    motor.controllerConfig.stallProtectSwitch = boardConfig.enableStallProtect;

    // 连接运动规划器到电机
    motor.AttachPlanner(&motionPlanner);
    motionPlanner.AttachConfig(&motor.motionParams);
    motor.motionPlanner->velocityTracker->SetVelocityAcc(motor.motionParams.ratedVelocityAcc);
    motor.motionPlanner->positionTracker->SetVelocityAcc(motor.motionParams.ratedVelocityAcc);
    motor.motionPlanner->currentTracker->SetCurrentAcc(motor.motionParams.ratedCurrent * 2);

    // 连接驱动器到电机并初始化
    motor.AttachDriver(&tb67H450);
    motor.driver->Init();

    // 连接编码器到电机并初始化
    motor.AttachEncoder(&mt6816);
    motor.encoder->Init();

    // 初始化电机核心控制
    motor.Init();

    /*------------- 初始化外设 -------------*/
    statusLed.SetLedState(0, false);  // LED0 熄灭
    statusLed.SetLedState(1, true);   // LED1 点亮

    // 设置按钮事件回调
    button1.SetOnEventListener(OnButton1Event);
    button2.SetOnEventListener(OnButton2Event);

    // 启动定时器中断
    HAL_TIM_Base_Start_IT(&htim1);  // TIM1: 100Hz (10ms) - 用于按钮、LED、温度采集
    HAL_TIM_Base_Start_IT(&htim4);  // TIM4: 20KHz (50us) - 用于电机闭环控制
    printf("TIM1 and TIM4 interrupts started.\r\n");

    // 检测开机时是否同时按下两个按钮（触发编码器校准）
    if (button1.IsPressed() && button2.IsPressed())
        encoderCalibrator.isTriggered = true;

    // 所有外设、控制对象、定时器与开机按键检查完成后，最后开放 CAN 过滤/收发/中断
    HAL_StatusTypeDef canStatus = CAN_StartWithNodeId((uint8_t)boardConfig.canNodeId);
    printf("[CAN] Started node=%lu status=%d\r\n", boardConfig.canNodeId, (int)canStatus);

    /* 主循环 ---------------------------------------------------------------*/
    for (;;) {
        encoderCalibrator.TickMainLoop();  // 编码器校准主循环处理
        UartReceiveCommand();              // 处理串口命令

        // 主循环低频采集温度（避免在 TIM1 ISR 中执行浮点 logf 与阻塞 printf）
        if (g_tempSampleDue)
        {
            g_tempSampleDue = false;
            boardConfig.motorTemperature = AdcGetChipTemperature();
        }

        // 处理配置保存请求
        if (boardConfig.configStatus == CONFIG_COMMIT)
        {
            boardConfig.configStatus = CONFIG_OK;
            eeprom.put(0, boardConfig);   // 保存配置到EEPROM
        } 
        // 处理恢复出厂设置请求
        else if (boardConfig.configStatus == CONFIG_RESTORE)
        {
            eeprom.put(0, boardConfig);   // 保存配置
            HAL_NVIC_SystemReset();       // 系统复位
        }
    }
    /*------- 闭环控制周期结束 ------*/
}

/* 事件回调函数 --------------------------------------------------------------*/

/**
 * @brief TIM1定时器回调函数 (100Hz, 10ms)
 * @details 处理按钮扫描、LED状态更新、温度采集等周期性任务
 */
extern "C" void Tim1Callback100Hz()
{
    static uint32_t count = 0;  // 静态计数器
    __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);  // 清除中断标志

    // 按钮状态扫描 (10ms周期)
    button1.Tick(TIM1_TICK_MS);
    button2.Tick(TIM1_TICK_MS);

    // LED状态更新
    statusLed.Tick(TIM1_TICK_MS, motor.state);

    // 温度采集逻辑：仅置标志位，由主循环执行采样
    if (boardConfig.enableTempWatch)
    {
        count++;
        if (count >= TEMP_COLLECT_INTERVAL)
        {
            g_tempSampleDue = true;
            count = 0;
        }
    }
}

/**
 * @brief TIM4定时器回调函数 (20KHz, 50us)
 * @details 电机闭环控制核心周期，执行FOC算法、位置/速度/电流环计算
 */
extern "C" void Tim4Callback20kHz()
{
    __HAL_TIM_CLEAR_IT(&htim4, TIM_IT_UPDATE);  // 清除中断标志

    // 如果正在校准编码器，则执行校准逻辑
    if (encoderCalibrator.isTriggered)
        encoderCalibrator.Tick20kHz();
    // 否则执行电机闭环控制
    else
        motor.Tick20kHz();
}

/**
 * @brief 按钮1事件处理函数
 * @param _event 按钮事件类型
 */
void OnButton1Event(ButtonEvent _event) {
    switch (_event) {
        case UP:
            printf("### Button1 UP! ###\r\n");
            break;
        case DOWN:
            printf("### Button1 DOWN! ###\r\n");
            break;
        case LONG_PRESS:
            printf("### Button1 LONG_PRESS! ###\r\n");
            // 长按触发编码器校准
            encoderCalibrator.isTriggered = true;
            encoderCalibrator.Tick20kHz();
            encoderCalibrator.TickMainLoop();
            break;
        case CLICK:
            printf("### Button1 CLICK! ###\r\n");
            // 单击切换电机启停状态
            if (motor.modeRunning != MODE_STOP)
            {
                boardConfig.defaultMode = motor.modeRunning;  // 保存当前模式
                motor.requestMode = MODE_STOP;                 // 停止电机
            } else
            {
                motor.requestMode = static_cast<Mode_t>(boardConfig.defaultMode); // 恢复之前的模式
            }
            break;
    }
}

/**
 * @brief 按钮2事件处理函数
 * @param _event 按钮事件类型
 */
void OnButton2Event(ButtonEvent _event) {
    switch (_event) {
        case UP:
            printf("### Button2 UP! ###\r\n");
            break;
        case DOWN:
            printf("### Button2 DOWN! ###\r\n");
            break;
        case LONG_PRESS:
            printf("### Button2 LONG_PRESS! ###\r\n");
            // 长按将当前设定值清零
            switch (motor.modeRunning)
            {
                case MODE_COMMAND_CURRENT:
                case MODE_PWM_CURRENT:
                    motor.SetCurrentSetPoint(0);   // 电流清零
                    break;
                case MODE_COMMAND_VELOCITY:
                case MODE_PWM_VELOCITY:
                    motor.SetVelocitySetPoint(0);  // 速度清零
                    break;
                case MODE_COMMAND_POSITION:
                case MODE_PWM_POSITION:
                    motor.SetPositionSetPoint(0);  // 位置清零
                    break;
                case MODE_COMMAND_Trajectory:
                case MODE_STEP_DIR:
                case MODE_STOP:
                    break;
            }
            break;
        case CLICK:
            printf("### Button2 CLICK! ###\r\n");
            motor.ClearStallFlag();  // 清除堵转标志
            break;
    }
}