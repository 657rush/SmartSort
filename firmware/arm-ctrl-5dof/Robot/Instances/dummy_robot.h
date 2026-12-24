/**
 * @file dummy_robot.h
 * @brief 6自由度机械臂实例化定义
 *
 * 定义机械臂实例 DummyRobot 和末端夹爪 DummyHand。
 * DummyRobot 集成6个步进电机（CtrlStepMotor）、运动学求解器（DOF6Kinematic）、
 * 命令解析器（CommandHandler）和电机调谐工具（TuningHelper），
 * 通过 fibre 协议暴露为网络可访问的属性和方法。
 *
 * 关节配置参数表：
 * | 关节 | current_limit | acceleration | dce_kp | dce_kv | dce_ki | dce_kd |
 * |------|---------------|--------------|--------|--------|--------|--------|
 * | J1   | 2             | 30           | 1000   | 80     | 200    | 250    |
 * | J2   | 2             | 30           | 1000   | 80     | 200    | 200    |
 * | J3   | 2             | 30           | 1500   | 80     | 200    | 250    |
 * | J4   | 2             | 30           | 1000   | 80     | 200    | 250    |
 * | J5   | 2             | 30           | 1000   | 80     | 200    | 250    |
 * | J6   | 2             | 30           | 1000   | 80     | 200    | 250    |
 */

#ifndef REF_STM32F4_FW_DUMMY_ROBOT_H
#define REF_STM32F4_FW_DUMMY_ROBOT_H

#include "cmsis_os.h"
#include "6dof_kinematic.h"
#include "ctrl_step.hpp"
#include "gripper_config.h"
#include "string"
#define ALL 0  ///< 广播节点ID，用于同时控制所有电机

/** 末端夹爪控制类
 *
 *  通过CAN总线（节点ID=7）控制机械臂末端夹爪。
 *  CAN协议：
 *  - mode=0x01: 设置最大电流限制
 *  - mode=0x02: 设置目标角度（开合度）
 */
class DummyHand
{
public:
    uint8_t nodeID = 7;          ///< CAN节点ID（固定为7）
    float maxCurrent = 0.7;      ///< 最大电流限制（A）

    /** 构造函数
     *  @param _hcan CAN总线句柄
     *  @param _id CAN节点ID
     */
    DummyHand(CAN_HandleTypeDef* _hcan, uint8_t _id);

    /** 设置夹爪开合角度
     *  @param _angle 目标角度（0~30度），0=闭合，30=最大张开
     */
    void SetAngle(float _angle);

    /** 设置最大电流限制
     *  @param _val 电流值（0~1 A）
     */
    void SetMaxCurrent(float _val);

    /** 使能/失能夹爪（使能时恢复电流，失能时电流置0）
     *  @param _enable true=使能，false=失能
     */
    void SetEnable(bool _enable);

    /** fibre协议定义：暴露夹爪控制接口 */
    auto MakeProtocolDefinitions()
    {
        return make_protocol_member_list(
            make_protocol_function("set_angle", *this, &DummyHand::SetAngle, "angle"),
            make_protocol_function("set_enable", *this, &DummyHand::SetEnable, "enable"),
            make_protocol_function("set_current_limit", *this, &DummyHand::SetMaxCurrent, "current")
        );
    }

private:
    CAN_HandleTypeDef* hcan;          ///< CAN总线句柄
    uint8_t canBuf[8];                ///< CAN数据缓冲区（8字节）
    CAN_TxHeaderTypeDef txHeader;     ///< CAN发送帧头
    float minAngle = 0;               ///< 最小角度限制
    float maxAngle = 45;              ///< 最大角度限制
};

/** 6自由度机械臂实例类
 *
 *  集成6个步进电机驱动器、运动学求解器、命令解析和电机调谐功能。
 *  通过CAN总线控制所有电机，支持关节空间运动(MoveJ)和笛卡尔空间运动(MoveL)。
 *
 *  CAN节点分配：
 *  - motorJ[0]: 广播节点（ALL），同时控制所有电机
 *  - motorJ[1-6]: 关节1到关节6的独立电机
 *  - hand: 夹爪（节点7）
 */
class DummyRobot
{
public:
    /** 构造函数：创建所有电机实例和运动学求解器
     *  @param _hcan CAN总线句柄
     */
    explicit DummyRobot(CAN_HandleTypeDef* _hcan);
    ~DummyRobot();

    /** 命令模式枚举 */
    enum CommandMode
    {
        COMMAND_TARGET_POINT_SEQUENTIAL = 1,     ///< 顺序执行：等待当前命令完成后才执行下一个
        COMMAND_TARGET_POINT_INTERRUPTABLE,       ///< 可打断：新命令立即中断当前运动
        COMMAND_CONTINUES_TRAJECTORY,             ///< 连续轨迹：降低速度比(0.3)，提高加速度，用于平滑轨迹
        COMMAND_MOTOR_TUNING                      ///< 电机调谐模式
    };

    /** 电机调谐辅助类
     *
     *  产生正弦波激励信号，用于电机PID参数整定。
     *  通过 tuningFlag 位掩码选择需要调谐的关节。
     *  tuningFlag bit0=J1, bit1=J2, ... bit5=J6
     */
    class TuningHelper
    {
    public:
        explicit TuningHelper(DummyRobot* _context) : context(_context) {}

        /** 设置调谐标志位（选择要调谐的关节）
         *  @param _flag 位掩码，bit0~bit5对应J1~J6
         */
        void SetTuningFlag(uint8_t _flag);

        /** 定时更新：计算正弦波角度并设置到电机
         *  @param _timeMillis 时间增量（毫秒）
         */
        void Tick(uint32_t _timeMillis);

        /** 设置正弦波频率和幅值
         *  @param _freq 频率（0.1~5 Hz）
         *  @param _amp 幅值（1~50 度）
         */
        void SetFreqAndAmp(float _freq, float _amp);

        /** fibre协议定义：暴露调谐接口 */
        auto MakeProtocolDefinitions()
        {
            return make_protocol_member_list(
                make_protocol_function("set_tuning_freq_amp", *this,
                                       &TuningHelper::SetFreqAndAmp, "freq", "amp"),
                make_protocol_function("set_tuning_flag", *this,
                                       &TuningHelper::SetTuningFlag, "flag")
            );
        }

    private:
        DummyRobot* context;       ///< 父类指针
        float time = 0;             ///< 累积时间（用于正弦波相位）
        uint8_t tuningFlag = 0;    ///< 调谐关节位掩码
        float frequency = 1;       ///< 正弦波频率（Hz）
        float amplitude = 1;       ///< 正弦波幅值（度）
    };
    TuningHelper tuningHelper = TuningHelper(this);

    // ======================== 常量定义 ========================

    const DOF6Kinematic::Joint6D_t REST_POSE = {0, -73, 180, 0, 0, 0}; ///< 上电默认姿态（休息位姿）
    const float DEFAULT_JOINT_SPEED = 30;  ///< 默认关节速度（度/秒）
    const DOF6Kinematic::Joint6D_t DEFAULT_JOINT_ACCELERATION_BASES = {150, 100, 200, 200, 200, 200}; ///< 各关节加速度基准值
    const float DEFAULT_JOINT_ACCELERATION_LOW = 30;    ///< 低加速度（0~100%），用于点对点模式
    const float DEFAULT_JOINT_ACCELERATION_HIGH = 100;  ///< 高加速度（0~100%），用于连续轨迹模式
    const CommandMode DEFAULT_COMMAND_MODE = COMMAND_TARGET_POINT_INTERRUPTABLE; ///< 默认命令模式

    // ======================== 状态变量 ========================

    DOF6Kinematic::Joint6D_t currentJoints = REST_POSE; ///< 当前关节角度（度）
    DOF6Kinematic::Joint6D_t targetJoints = REST_POSE;  ///< 目标关节角度（度）
    DOF6Kinematic::Joint6D_t initPose = REST_POSE;      ///< 初始姿态（校准后的零位）
    DOF6Kinematic::Pose6D_t currentPose6D = {};          ///< 当前末端位姿
    volatile uint8_t jointsStateFlag = 0b00000000;      ///< 关节运动完成标志位，bit1~bit6对应J1~J6，1=已完成
    CommandMode commandMode = DEFAULT_COMMAND_MODE;      ///< 当前命令模式
    CtrlStepMotor* motorJ[7] = {nullptr};                ///< 电机实例数组，[0]=广播，[1-6]=J1-J6
    DummyHand* hand = {nullptr};                         ///< 夹爪实例

    // ======================== 公共方法 ========================

    /** 初始化：先发现电机，再设置默认命令模式和关节速度 */
    void Init();

    /** 扫描所有关节电机（发角度查询），标记在线/离线状态
     *  应该在 CAN 服务启动并稳定后调用一次（Init 内部已自动调用）
     */
    void DiscoverMotors();

    /** 检查指定节点电机是否在线
     *  @param _id 节点 ID（1~6）
     *  @return true=最近收到过该电机的回包
     */
    bool IsMotorOnline(uint8_t _id);

    /** 获取当前在线电机数量
     *  @return 1~6
     */
    uint8_t OnlineCount();

    /** 主动轮询 6 轴角度以刷新在线状态与缓存关节角 */
    void RefreshOnlineAngles();

    /** 关节空间运动（MoveJ）：指定6个关节目标角度
     *  自动计算各关节同步速度，确保所有关节同时到达目标
     *  @param _j1~_j6 目标关节角度（度）
     *  @return true=有效运动，false=角度超出限位
     */
    bool MoveJ(float _j1, float _j2, float _j3, float _j4, float _j5, float _j6);

    /** 笛卡尔空间运动（MoveL）：指定末端位姿，自动求解逆运动学
     *  从8组IK解中选择关节角变化最小的解
     *  @param _x, _y, _z 末端位置（mm）
     *  @param _a, _b, _c 末端ZYX欧拉角（度）
     *  @return true=有效运动，false=目标不可达
     */
    bool MoveL(float _x, float _y, float _z, float _a, float _b, float _c);

    /** 发送关节运动指令到电机（实际执行） */
    void MoveJoints(DOF6Kinematic::Joint6D_t _joints, uint8_t* dispatchedMask = nullptr);

    /** 设置关节速度（0~100%）
     *  @param _speed 速度百分比
     */
    void SetJointSpeed(float _speed);

    /** 设置关节加速度（0~100%）
     *  @param _acc 加速度百分比，乘以各关节的加速度基准值
     */
    void SetJointAcceleration(float _acc);

    /** 请求更新所有关节角度（发送CAN查询帧） */
    void UpdateJointAngles();

    /** 关节角度更新回调（CAN接收中断调用）
     *  更新 currentJoints 和 jointsStateFlag
     */
    void UpdateJointAnglesCallback();

    /** 夹爪力反馈抓取结果 */
    enum GripResult
    {
        GRIP_OK = 0,       ///< 夹稳停夹或已到位
        GRIP_EMPTY,        ///< 到达最大闭合角仍未受力（抓空）
        GRIP_OFFLINE,      ///< J6 驱动板离线
        GRIP_NOT_ENABLED,  ///< 机械臂未使能
        GRIP_STOPPED,      ///< 运动中被急停/失能中断
        GRIP_TIMEOUT       ///< 超时未完成
    };

    /** 通过正运动学更新当前末端位姿 */
    void UpdateJointPose6D();

    /** 夹爪力反馈夹紧（复用 J6，动态限流仅写 RAM 不擦 Flash）
     *  @param targetDeg 目标闭合角（度，0=全开，正角=夹紧）
     *  @param currentLimitA 防损电流限幅（A）
     *  @param outDeg 可选：输出最终停止角度（度）
     *  @param outCurrent 可选：输出最终相电流（A）
     */
    GripResult Grip(float targetDeg, float currentLimitA,
                    float* outDeg = nullptr, float* outCurrent = nullptr);

    /** 夹爪松开至目标开角（默认 MAX_OPEN_DEG=4160° 全开并恢复默认电流） */
    GripResult Release(float openDeg = GripperConfig::MAX_OPEN_DEG, float* outDeg = nullptr);

    /** 重启所有电机和MCU */
    void Reboot();

    /** 全局使能/失能所有电机
     *  @param _enable true=使能，false=失能
     */
    void SetEnable(bool _enable);

    void SetRGBEnable(bool _enable);       ///< 设置RGB灯使能
    bool GetRGBEnabled();                  ///< 获取RGB灯使能状态
    void SetRGBMode(uint32_t mode);        ///< 设置RGB灯模式
    uint32_t GetRGBMode();                 ///< 获取RGB灯模式

    /** 校准零位偏移
     *  流程：手动对准L形姿态 → 记录零位 → 回到休息位 → 再次记录 → 重启
     */
    void CalibrateHomeOffset();

    /** 回零：慢速移动到初始零位姿态 */
    void Homing();

    /** 回休息位：慢速移动到REST_POSE */
    void Resting();

    /** 检查是否正在运动
     *  @return true=至少有一个关节仍在运动
     */
    bool IsMoving();

    /** 检查是否已使能
     *  @return true=所有电机已使能
     */
    bool IsEnabled();

    /** 设置命令模式
     *  @param _mode 命令模式（CommandMode枚举值）
     */
    void SetCommandMode(uint32_t _mode);

    /** fibre协议定义：暴露机械臂所有控制接口 */
    auto MakeProtocolDefinitions()
    {
        return make_protocol_member_list(
            make_protocol_function("calibrate_home_offset", *this, &DummyRobot::CalibrateHomeOffset),
            make_protocol_function("homing", *this, &DummyRobot::Homing),
            make_protocol_function("resting", *this, &DummyRobot::Resting),
            make_protocol_object("joint_1", motorJ[1]->MakeProtocolDefinitions()),
            make_protocol_object("joint_2", motorJ[2]->MakeProtocolDefinitions()),
            make_protocol_object("joint_3", motorJ[3]->MakeProtocolDefinitions()),
            make_protocol_object("joint_4", motorJ[4]->MakeProtocolDefinitions()),
            make_protocol_object("joint_5", motorJ[5]->MakeProtocolDefinitions()),
            make_protocol_object("joint_6", motorJ[6]->MakeProtocolDefinitions()),
            make_protocol_object("joint_all", motorJ[ALL]->MakeProtocolDefinitions()),
            make_protocol_object("hand", hand->MakeProtocolDefinitions()),
            make_protocol_function("reboot", *this, &DummyRobot::Reboot),
            make_protocol_function("set_enable", *this, &DummyRobot::SetEnable, "enable"),
            make_protocol_function("set_rgb_enable", *this, &DummyRobot::SetRGBEnable, "enable"),
            make_protocol_function("set_rgb_mode", *this, &DummyRobot::SetRGBMode, "mode"),
            make_protocol_function("move_j", *this, &DummyRobot::MoveJ, "j1", "j2", "j3", "j4", "j5", "j6"),
            make_protocol_function("move_l", *this, &DummyRobot::MoveL, "x", "y", "z", "a", "b", "c"),
            make_protocol_function("set_joint_speed", *this, &DummyRobot::SetJointSpeed, "speed"),
            make_protocol_function("set_joint_acc", *this, &DummyRobot::SetJointAcceleration, "acc"),
            make_protocol_function("set_command_mode", *this, &DummyRobot::SetCommandMode, "mode"),
            make_protocol_object("tuning", tuningHelper.MakeProtocolDefinitions())
        );
    }

    /** 命令处理器：基于FreeRTOS消息队列的命令缓冲和解析
     *
     *  支持的命令格式：
     *  - ">j1,j2,j3,j4,j5,j6" 或 ">j1,...,j6,speed" : 关节空间运动
     *  - "&..." : 同上（MoveJ）
     *  - "@x,y,z,a,b,c" 或 "@x,...,c,speed" : 笛卡尔空间运动
     */
    class CommandHandler
    {
    public:
        explicit CommandHandler(DummyRobot* _context) : context(_context)
        {
            commandFifo = osMessageQueueNew(16, 64, nullptr);  ///< 创建消息队列：16条×64字节
        }

        /** 将命令字符串推入FIFO队列
         *  @param _cmd 命令字符串
         *  @return 队列剩余空间
         */
        uint32_t Push(const std::string &_cmd);

        /** 从FIFO队列弹出命令字符串
         *  @param timeout 超时时间（ms）
         *  @return 命令字符串
         */
        std::string Pop(uint32_t timeout);

        /** 解析并执行命令字符串
         *  @param _cmd 命令字符串
         *  @return 队列剩余空间
         */
        uint32_t ParseCommand(const std::string &_cmd);

        /** 获取队列剩余空间 */
        uint32_t GetSpace();

        /** 清空命令队列 */
        void ClearFifo();

        /** 紧急停止：立即停止当前运动，失能电机 */
        void EmergencyStop();

    private:
        DummyRobot* context;              ///< 父类指针
        osMessageQueueId_t commandFifo;   ///< FreeRTOS消息队列句柄
        char strBuffer[64]{};             ///< 字符串缓冲区
    };
    CommandHandler commandHandler = CommandHandler(this);

private:
    CAN_HandleTypeDef* hcan;                              ///< CAN总线句柄
    float jointSpeed = DEFAULT_JOINT_SPEED;               ///< 当前关节速度（度/秒）
    float jointSpeedRatio = 1;                            ///< 速度比例系数（连续轨迹模式=0.3）
    DOF6Kinematic::Joint6D_t dynamicJointSpeeds = {1, 1, 1, 1, 1, 1}; ///< 各关节动态速度（同步用）
    DOF6Kinematic* dof6Solver;                            ///< 运动学求解器
    bool isEnabled = false;                               ///< 电机使能状态
    bool isRGBEnabled = false;                            ///< RGB灯使能状态
    uint32_t rgbMode = 0;                                 ///< RGB灯模式
};

#endif //REF_STM32F4_FW_DUMMY_ROBOT_H
