/**
 * @file dummy_robot.cpp
 * @brief 6自由度机械臂实例化实现
 *
 * 实现 DummyRobot 和 DummyHand 的所有方法。
 * 包含关节/笛卡尔空间运动、命令解析、电机调谐、零位校准等功能。
 */

#include "can.h"
#include "communication.hpp"
#include "dummy_robot.h"
#include "gripper_config.h"
#include <cmath>

/** 求前5个姿态关节（J1~J5）角差值的绝对值最大值及其索引
 *  5 轴版中 J6 已解耦为机械夹爪，不参与姿态同步与最近解计算
 */
inline float AbsMaxOf5(DOF6Kinematic::Joint6D_t _joints, uint8_t &_index)
{
    float max = -1;
    _index = 0;
    for (uint8_t i = 0; i < 5; i++)
    {
        if (abs(_joints.a[i]) > max)
        {
            max = abs(_joints.a[i]);
            _index = i;
        }
    }

    return max;
}

/** 求6个关节角差值的绝对值最大值及其索引
 *  用于计算关节同步运动所需的时间（以最慢关节为准）
 *  @param _joints 关节角差值
 *  @param _index 输出：最大差值对应的关节索引（0~5）
 *  @return 最大绝对值
 */
inline float AbsMaxOf6(DOF6Kinematic::Joint6D_t _joints, uint8_t &_index)
{
    float max = -1;
    for (uint8_t i = 0; i < 6; i++)
    {
        if (abs(_joints.a[i]) > max)
        {
            max = abs(_joints.a[i]);
            _index = i;
        }
    }

    return max;
}


// ======================== 全局实例定义 ========================

/** 全局机械臂实例
 *  @note hcan1 在 can.c 中定义，这里声明为外部引用
 */
DummyRobot dummy(&hcan1);


// ======================== DummyRobot 构造/析构 ========================

/** 构造函数：创建所有电机驱动实例和运动学求解器
 *
 *  电机参数配置：
 *  | 关节 | CAN ID | 反转 | 减速比 | 角度限制 |
 *  |------|--------|------|--------|----------|
 *  | ALL  | 0      | 否   | 1      | ±180°   |
 *  | J1   | 1      | 是   | 50     | ±170°   |
 *  | J2   | 2      | 是   | 50     | -73~90° |
 *  | J3   | 3      | 否   | 50     | 35~180° |
 *  | J4   | 4      | 是   | 50     | ±180°   |
 *  | J5   | 5      | 是   | 50     | ±120°   |
 *  | J6   | 6      | 否   | 1      | ±720°   |
 *  | Hand | 7      | -    | -      | -        |
 *
 *  DH参数（米）：底座高0.109, 底座偏移0.035, 大臂0.146, 小臂0.115, 肘偏移0.052, 腕0.072
 */
DummyRobot::DummyRobot(CAN_HandleTypeDef* _hcan) :
    hcan(_hcan)
{
    motorJ[ALL] = new CtrlStepMotor(_hcan, 0, false, 1, -180, 180);
    motorJ[1] = new CtrlStepMotor(_hcan, 1, true, 50, -170, 170);
    motorJ[2] = new CtrlStepMotor(_hcan, 2, true, 50, -73, 90);
    motorJ[3] = new CtrlStepMotor(_hcan, 3, false, 50, 35, 180);
    motorJ[4] = new CtrlStepMotor(_hcan, 4, true, 50, -180, 180);
    motorJ[5] = new CtrlStepMotor(_hcan, 5, true, 50, -120, 120);
    // 5 轴姿态 + J6 机械夹爪解耦版：参数集中配置于 User/gripper_config.h
    motorJ[6] = new CtrlStepMotor(_hcan, 6, false, 1,
                                  GripperConfig::MIN_ANGLE_DEG, GripperConfig::MAX_CLOSE_DEG);
    hand = new DummyHand(_hcan, 7);

    dof6Solver = new DOF6Kinematic(0.109f, 0.035f, 0.146f, 0.115f, 0.052f,
                                   GripperConfig::TOTAL_WRIST_M);
}


DummyRobot::~DummyRobot()
{
    for (int j = 0; j <= 6; j++)
        delete motorJ[j];

    delete hand;
    delete dof6Solver;
}


// ======================== 基础控制 ========================

// 在线/发现相关配置
#define MOTOR_ONLINE_TIMEOUT_MS   2000   // 超过该时长无回包视为离线
#define MOTOR_DISCOVERY_PER_QUERY_MS 20  // 单电机查询间隔（错峰避免争邮箱）
#define MOTOR_DISCOVERY_WAIT_MS      200 // 查询后等待回包时间

/** 初始化：先发现电机，再设置默认命令模式和关节速度 */
void DummyRobot::Init()
{
    printf("[Init] Discovering motors...\r\n");
    DiscoverMotors();

    printf("[Init] Setting command mode...\r\n");
    SetCommandMode(DEFAULT_COMMAND_MODE);

    printf("[Init] Setting joint speed...\r\n");
    SetJointSpeed(DEFAULT_JOINT_SPEED);

    uint8_t online = OnlineCount();
    printf("[Init] %d/6 motors online, robot %s\r\n",
           online, online >= 4 ? "READY" : "DEGRADED");
}

/** 扫描所有关节电机：最多 3 轮自动补扫，提前全在线即退出 */
void DummyRobot::DiscoverMotors()
{
    // 第 1 轮前先清空旧状态
    for (int i = 1; i <= 6; i++) {
        motorJ[i]->lastRxTick = 0;
        motorJ[i]->isOnline   = false;
    }

    for (int round = 0; round < 3; round++) {
        bool queried = false;
        // 错峰发角度查询（避免同时塞满 3 个邮箱）
        for (int i = 1; i <= 6; i++) {
            if (round == 0 || !IsMotorOnline(i)) {
                motorJ[i]->UpdateAngle();
                osDelay(MOTOR_DISCOVERY_PER_QUERY_MS);
                queried = true;
            }
        }
        if (!queried)
            break;

        // 等回包到齐
        osDelay(MOTOR_DISCOVERY_WAIT_MS);

        if (OnlineCount() == 6)
            break;
    }

    for (int i = 1; i <= 6; i++) {
        motorJ[i]->isOnline = IsMotorOnline(i);
        printf("[DISCOVERY] Motor %d: %s (lastRx=%lu ms ago)\r\n",
               i, motorJ[i]->isOnline ? "ONLINE" : "OFFLINE",
               motorJ[i]->lastRxTick ? (HAL_GetTick() - motorJ[i]->lastRxTick) : 0UL);
    }
}

/** 检查指定节点电机是否在线（基于 lastRxTick） */
bool DummyRobot::IsMotorOnline(uint8_t _id)
{
    if (_id < 1 || _id > 6) return false;
    if (motorJ[_id]->lastRxTick == 0) return false;
    return (HAL_GetTick() - motorJ[_id]->lastRxTick) < MOTOR_ONLINE_TIMEOUT_MS;
}

/** 统计在线电机数量 */
uint8_t DummyRobot::OnlineCount()
{
    uint8_t cnt = 0;
    for (int i = 1; i <= 6; i++)
        if (IsMotorOnline(i)) cnt++;
    return cnt;
}


/** 重启：先发送CAN广播重启所有电机，等待500ms后系统复位 */
void DummyRobot::Reboot()
{
    motorJ[ALL]->Reboot();
    osDelay(500); // waiting for all joints done
    HAL_NVIC_SystemReset();
}

/** 发送关节运动指令到6个电机
 *  每个关节角度 = 目标角度 - 初始零位偏移
 *  @param _joints 目标关节角度（度）
 */
void DummyRobot::MoveJoints(DOF6Kinematic::Joint6D_t _joints, uint8_t* dispatchedMask)
{
    if (dispatchedMask)
        *dispatchedMask = 0;
    // 5 轴版：仅驱动姿态轴 J1~J5，J6 夹爪保持独立控制不被覆盖
    for (int j = 1; j <= 5; j++)
    {
        if (IsMotorOnline(j))
        {
            motorJ[j]->SetAngleWithVelocityLimit(_joints.a[j - 1] - initPose.a[j - 1],
                                                 dynamicJointSpeeds.a[j - 1]);
            osDelay(2); // 错峰发送，防止连续帧塞爆 bxCAN 3 个发送邮箱
            if (dispatchedMask)
                *dispatchedMask |= static_cast<uint8_t>(1U << (j - 1));
        }
    }
}


// ======================== 运动控制 ========================

/** 关节空间运动（MoveJ）
 *
 *  算法：
 *  1. 检查目标角度是否超出各关节限位
 *  2. 计算各关节角度差值，以最大差值关节为基准计算同步时间
 *  3. 根据时间反算各关节速度，确保所有关节同时到达
 *  4. 更新目标关节角和状态标志
 *
 *  @param _j1~_j6 目标关节角度（度）
 *  @return true=有效运动，false=角度超出限位
 */
bool DummyRobot::MoveJ(float _j1, float _j2, float _j3, float _j4, float _j5, float _j6)
{
    (void)_j6;
    // 5 轴版：保留 6 参数签名以兼容串口/Fibre，但冻结 J6 为当前夹爪角
    DOF6Kinematic::Joint6D_t targetJointsTmp(_j1, _j2, _j3, _j4, _j5, currentJoints.a[5]);
    bool valid = true;

    // Step 1: 仅检查 J1~J5 是否超出限位
    for (int j = 1; j <= 5; j++)
    {
        if (targetJointsTmp.a[j - 1] > motorJ[j]->angleLimitMax ||
            targetJointsTmp.a[j - 1] < motorJ[j]->angleLimitMin)
            valid = false;
    }

    if (valid)
    {
        // Step 2: 仅按 J1~J5 最大差值计算同步时间
        DOF6Kinematic::Joint6D_t deltaJoints = targetJointsTmp - currentJoints;
        uint8_t index;
        float maxAngle = AbsMaxOf5(deltaJoints, index);
        float time = maxAngle * (float) (motorJ[index + 1]->reduction) / jointSpeed;
        if (time > 0.001f) {
            for (int j = 1; j <= 5; j++)
            {
                float spd = abs(deltaJoints.a[j - 1] * (float) (motorJ[j]->reduction) / time * 0.1f); //0~10r/s
                if (spd < 0.5f) spd = 0.5f;   // 防止微小位移轴被下发 vel=0 导致永不报 FINISH
                if (spd > 10.0f) spd = 10.0f;
                dynamicJointSpeeds.a[j - 1] = spd;
            }
        } else {
            for (int j = 1; j <= 5; j++)
                dynamicJointSpeeds.a[j - 1] = 1.0f;
        }
        dynamicJointSpeeds.a[5] = 1.0f;

        jointsStateFlag &= ~0b0111110;
        targetJoints = targetJointsTmp;

        return true;
    }

    return false;
}


/** 笛卡尔空间运动（MoveL）
 *
 *  算法：
 *  1. 通过逆运动学求解8组关节角解
 *  2. 排除超出各关节限位的无效解
 *  3. 从有效解中选择关节角变化最小（离当前姿态最近）的解
 *  4. 调用 MoveJ 执行关节运动
 *
 *  @param _x, _y, _z 末端位置（mm）
 *  @param _a, _b, _c 末端ZYX欧拉角（度）
 *  @return true=有效运动，false=目标不可达或无有效解
 */
bool DummyRobot::MoveL(float _x, float _y, float _z, float _a, float _b, float _c)
{
    DOF6Kinematic::Pose6D_t pose6D(_x, _y, _z, _a, _b, _c);
    DOF6Kinematic::IKSolves_t ikSolves{};
    DOF6Kinematic::Joint6D_t lastJoint6D{};
    // SolveIK 内部以弧度计算奇异态默认值，此处必须传入弧度；5 轴版将 J6 置 0 解耦
    for (int j = 0; j < 5; j++)
        lastJoint6D.a[j] = currentJoints.a[j] * 0.017453292519943295f;
    lastJoint6D.a[5] = 0.0f;

    dof6Solver->SolveIK(pose6D, lastJoint6D, ikSolves);

    bool valid[8];
    int validCnt = 0;

    for (int i = 0; i < 8; i++)
    {
        valid[i] = true;

        // 5 轴版：仅检查 J1~J5 限位，避免 J6 夹爪限位误杀合法逆解
        for (int j = 1; j <= 5; j++)
        {
            float ang = ikSolves.config[i].a[j - 1];
            if (!isfinite(ang) ||
                ang > motorJ[j]->angleLimitMax ||
                ang < motorJ[j]->angleLimitMin)
            {
                valid[i] = false;
                break;
            }
        }

        // 用正运动学复核位置误差（<= 2.0 mm），将 J6 置 0 避免夹爪多圈角干扰
        if (valid[i])
        {
            DOF6Kinematic::Joint6D_t fkJoints = ikSolves.config[i];
            fkJoints.a[5] = 0.0f;
            DOF6Kinematic::Pose6D_t fkPose{};
            dof6Solver->SolveFK(fkJoints, fkPose);
            float dx = fkPose.X * 1000.0f - _x;
            float dy = fkPose.Y * 1000.0f - _y;
            float dz = fkPose.Z * 1000.0f - _z;
            if (!isfinite(dx) || !isfinite(dy) || !isfinite(dz) ||
                (dx * dx + dy * dy + dz * dz) > 4.0f)
            {
                valid[i] = false;
            }
        }

        if (valid[i]) validCnt++;
    }

    if (validCnt)
    {
        float min = 1000;
        uint8_t indexConfig = 0, indexJoint = 0;
        for (int i = 0; i < 8; i++)
        {
            if (valid[i])
            {
                for (int j = 0; j < 5; j++)
                    lastJoint6D.a[j] = ikSolves.config[i].a[j];
                lastJoint6D.a[5] = currentJoints.a[5];
                DOF6Kinematic::Joint6D_t tmp = currentJoints - lastJoint6D;
                float maxAngle = AbsMaxOf5(tmp, indexJoint);
                if (maxAngle < min)
                {
                    min = maxAngle;
                    indexConfig = i;
                }
            }
        }

        // 下发时冻结 J6 为当前夹爪角，不随逆解覆盖
        return MoveJ(ikSolves.config[indexConfig].a[0], ikSolves.config[indexConfig].a[1],
                     ikSolves.config[indexConfig].a[2], ikSolves.config[indexConfig].a[3],
                     ikSolves.config[indexConfig].a[4], currentJoints.a[5]);
    }

    return false;
}

// ======================== 状态更新 ========================

/** 通过广播节点请求更新所有关节角度 */
void DummyRobot::UpdateJointAngles()
{
    motorJ[ALL]->UpdateAngle();
}


/** 关节角度更新回调（CAN接收中断中调用）
 *  更新当前关节角和运动完成标志
 *  jointsStateFlag bit1~bit6: 1=该关节已完成运动
 */
void DummyRobot::UpdateJointAnglesCallback()
{
    for (int i = 1; i <= 6; i++)
    {
        currentJoints.a[i - 1] = motorJ[i]->angle + initPose.a[i - 1];

        if (motorJ[i]->state == CtrlStepMotor::FINISH)
            jointsStateFlag |= (1 << i);
        else
            jointsStateFlag &= ~(1 << i);
    }
}


// ======================== 参数设置 ========================

/** 设置关节速度（0~100%）
 *  实际速度 = _speed * jointSpeedRatio（度/秒）
 */
void DummyRobot::SetJointSpeed(float _speed)
{
    if (_speed < 0)_speed = 0;
    else if (_speed > 100) _speed = 100;

    jointSpeed = _speed * jointSpeedRatio;
}


/** 设置关节加速度（0~100%）
 *  实际加速度 = _acc/100 × 各关节加速度基准值
 */
void DummyRobot::SetJointAcceleration(float _acc)
{
    if (_acc < 0)_acc = 0;
    else if (_acc > 100) _acc = 100;

    for (int i = 1; i <= 6; i++)
        motorJ[i]->SetAcceleration(_acc / 100 * DEFAULT_JOINT_ACCELERATION_BASES.a[i - 1]);
}


// ======================== 校准与回零 ========================

/** 校准零位偏移
 *
 *  流程：
 *  1. 失能（停止周期性位置更新），但保持电机使能
 *  2. 降低J2/J3电流限制（方便手动对准L形姿态）
 *  3. 手动对准L形姿态后，第一次记录零位
 *  4. 自动回到休息位姿，第二次记录零位
 *  5. 恢复电流限制，重启系统
 */
void DummyRobot::CalibrateHomeOffset()
{
    // Disable FixUpdate, but not disable motors
    isEnabled = false;
    motorJ[ALL]->SetEnable(true);

    // 1.Manually move joints to L-Pose [precisely]
    // ...
    motorJ[2]->SetCurrentLimit(0.5);
    motorJ[3]->SetCurrentLimit(0.5);
    osDelay(500);

    // 2.Apply Home-Offset the first time
    motorJ[ALL]->ApplyPositionAsHome();
    osDelay(500);

    // 3.Go to Resting-Pose
    initPose = DOF6Kinematic::Joint6D_t(0, 0, 90, 0, 0, 0);
    currentJoints = DOF6Kinematic::Joint6D_t(0, 0, 90, 0, 0, 0);
    Resting();
    osDelay(500);

    // 4.Apply Home-Offset the second time
    motorJ[ALL]->ApplyPositionAsHome();
    osDelay(500);
    motorJ[2]->SetCurrentLimit(1);
    motorJ[3]->SetCurrentLimit(1);
    osDelay(500);

    Reboot();
}


/** 回零：以10度/秒慢速移动到初始零位姿态(0,0,90,0,0)，保持夹爪 J6 不动 */
void DummyRobot::Homing()
{
    float lastSpeed = jointSpeed;
    SetJointSpeed(10);

    MoveJ(0, 0, 90, 0, 0, currentJoints.a[5]);
    MoveJoints(targetJoints);
    while (IsMoving())
        osDelay(10);

    SetJointSpeed(lastSpeed);
}


/** 回休息位：以10度/秒慢速移动到REST_POSE，保持夹爪 J6 不动 */
void DummyRobot::Resting()
{
    float lastSpeed = jointSpeed;
    SetJointSpeed(10);

    MoveJ(REST_POSE.a[0], REST_POSE.a[1], REST_POSE.a[2],
          REST_POSE.a[3], REST_POSE.a[4], currentJoints.a[5]);
    MoveJoints(targetJoints);
    while (IsMoving())
        osDelay(10);

    SetJointSpeed(lastSpeed);
}


/** 全局使能/失能所有电机
 *  使能时：先重新发现一遍，然后逐个给在线电机发单播使能
 *         离线的电机明确报告（不"假装成功"）
 *  失能时：用广播帧（不区分在线状态）
 */
void DummyRobot::SetEnable(bool _enable)
{
    if (_enable) {
        // 重新扫描一下，刚掉线/刚上电的电机也能被识别
        DiscoverMotors();

        // 逐个给在线电机发单播使能
        int enabledCount = 0;
        for (int i = 1; i <= 6; i++) {
            if (IsMotorOnline(i)) {
                motorJ[i]->SetEnable(true);
                osDelay(2);   // 错峰避免争邮箱
                enabledCount++;
            } else {
                printf("[Enable] Skip motor %d (offline)\r\n", i);
            }
        }
        printf("[Enable] %d/6 motors enabled\r\n", enabledCount);
    } else {
        // 失能一律用广播，不影响在线电机
        motorJ[ALL]->SetEnable(false);
    }
    isEnabled = _enable;
}

/** 启用/禁用RGB灯 */
void DummyRobot::SetRGBEnable(bool _enable)
{
    isRGBEnabled = _enable;
}

/** 获取RGB灯是否启用 */
bool DummyRobot::GetRGBEnabled()
{
    return isRGBEnabled;
}

/** 设置RGB灯效模式 */
void DummyRobot::SetRGBMode(uint32_t mode)
{
    rgbMode = mode;
}

/** 获取RGB灯效模式 */
uint32_t DummyRobot::GetRGBMode()
{
    return rgbMode;
}

/** 通过正运动学更新当前末端位姿（m→mm），5 轴版将 J6 置 0 避免夹爪角污染欧拉角 */
void DummyRobot::UpdateJointPose6D()
{
    DOF6Kinematic::Joint6D_t poseJoints = currentJoints;
    poseJoints.a[5] = 0.0f;
    dof6Solver->SolveFK(poseJoints, currentPose6D);
    currentPose6D.X *= 1000; // m -> mm
    currentPose6D.Y *= 1000; // m -> mm
    currentPose6D.Z *= 1000; // m -> mm
}


/** 夹爪力反馈夹紧（复用 J6 / CAN ID 6，RAM 临时限流不擦 Flash） */
DummyRobot::GripResult DummyRobot::Grip(float targetDeg, float currentLimitA,
                                        float* outDeg, float* outCurrent)
{
    if (!IsEnabled())
        return GRIP_NOT_ENABLED;

    CtrlStepMotor* gripper = motorJ[6];
    extern volatile bool g_can_rx_verbose;
    bool prevVerbose = g_can_rx_verbose;
    g_can_rx_verbose = false;

    // 先单播探测一次 J6，避免空闲超过 2s 后 lastRxTick 过期误判 GRIP_OFFLINE
    uint32_t probeRev = gripper->angleRevision;
    gripper->UpdateAngle();
    uint32_t probeStart = HAL_GetTick();
    while (gripper->angleRevision == probeRev && (HAL_GetTick() - probeStart) < 60)
        osDelay(1);
    if (!IsMotorOnline(6))
    {
        g_can_rx_verbose = prevVerbose;
        return GRIP_OFFLINE;
    }

    if (targetDeg < 0.0f) targetDeg = 0.0f;
    if (targetDeg > GripperConfig::MAX_CLOSE_DEG) targetDeg = GripperConfig::MAX_CLOSE_DEG;
    if (currentLimitA < 0.15f) currentLimitA = 0.15f;
    if (currentLimitA > 1.5f) currentLimitA = 1.5f;

    // 仅写 RAM 限流，避免高频抓取擦损驱动板 Flash
    gripper->SetCurrentLimitTransient(currentLimitA);
    osDelay(5);
    gripper->SetAngleWithVelocityLimit(targetDeg - initPose.a[5], GripperConfig::GRIP_VEL_RPS);

    uint32_t tStart = HAL_GetTick();
    uint32_t stallSince = 0;
    float stallAnchorDeg = currentJoints.a[5];
    float lastDeg = currentJoints.a[5];
    float lastCur = 0.0f;
    float detectCur = currentLimitA * GripperConfig::GRIP_DETECT_RATIO;
    float emptyThreshold = GripperConfig::MAX_CLOSE_DEG - GripperConfig::EMPTY_MARGIN_DEG;

    GripResult result = GRIP_TIMEOUT;

    while ((HAL_GetTick() - tStart) < GripperConfig::GRIP_TIMEOUT_MS)
    {
        if (!IsEnabled())
        {
            result = GRIP_STOPPED;
            break;
        }

        osDelay(30);

        uint32_t aRev = gripper->angleRevision;
        gripper->UpdateAngle();
        uint32_t tw = HAL_GetTick();
        while (gripper->angleRevision == aRev && (HAL_GetTick() - tw) < 20)
            osDelay(1);
        lastDeg = currentJoints.a[5];

        uint32_t cRev = gripper->currentRevision;
        gripper->UpdateCurrent();
        tw = HAL_GetTick();
        while (gripper->currentRevision == cRev && (HAL_GetTick() - tw) < 20)
            osDelay(1);
        lastCur = (gripper->currentRevision != cRev) ? gripper->lastCurrent : lastCur;

        uint32_t elapsed = HAL_GetTick() - tStart;
        // 跳过前 120ms 启动加速瞬态电流
        if (elapsed >= 120)
        {
            if (fabsf(lastCur) >= detectCur)
            {
                if (stallSince == 0 || fabsf(lastDeg - stallAnchorDeg) > GripperConfig::STALL_DELTA_DEG)
                {
                    stallSince = HAL_GetTick();
                    stallAnchorDeg = lastDeg;
                }
                else if ((HAL_GetTick() - stallSince) >= GripperConfig::STALL_WINDOW_MS)
                {
                    if (lastDeg < emptyThreshold)
                    {
                        // 夹稳物体后锁定当前位置防堵转过热
                        gripper->SetAngle(lastDeg - initPose.a[5]);
                        result = GRIP_OK;
                    }
                    else
                    {
                        result = GRIP_EMPTY;
                    }
                    break;
                }
            }
            else
            {
                stallSince = 0;
            }

            if (gripper->state == CtrlStepMotor::FINISH || fabsf(lastDeg - targetDeg) <= 2.0f)
            {
                if (targetDeg >= emptyThreshold && fabsf(lastCur) < detectCur)
                    result = GRIP_EMPTY;
                else
                    result = GRIP_OK;
                break;
            }
        }
    }

    if (result == GRIP_TIMEOUT)
        gripper->SetAngle(lastDeg - initPose.a[5]);

    g_can_rx_verbose = prevVerbose;
    if (outDeg) *outDeg = lastDeg;
    if (outCurrent) *outCurrent = lastCur;
    return result;
}


/** 夹爪松开至目标开角（默认 0° 全开并恢复默认电流限幅） */
DummyRobot::GripResult DummyRobot::Release(float openDeg, float* outDeg)
{
    if (!IsEnabled())
        return GRIP_NOT_ENABLED;

    CtrlStepMotor* gripper = motorJ[6];
    extern volatile bool g_can_rx_verbose;
    bool prevVerbose = g_can_rx_verbose;
    g_can_rx_verbose = false;

    // 先单播探测一次 J6，避免空闲超过 2s 后 lastRxTick 过期误判 GRIP_OFFLINE
    uint32_t probeRev = gripper->angleRevision;
    gripper->UpdateAngle();
    uint32_t probeStart = HAL_GetTick();
    while (gripper->angleRevision == probeRev && (HAL_GetTick() - probeStart) < 60)
        osDelay(1);
    if (!IsMotorOnline(6))
    {
        g_can_rx_verbose = prevVerbose;
        return GRIP_OFFLINE;
    }

    if (openDeg < GripperConfig::MIN_ANGLE_DEG) openDeg = GripperConfig::MIN_ANGLE_DEG;
    if (openDeg > GripperConfig::MAX_CLOSE_DEG) openDeg = GripperConfig::MAX_CLOSE_DEG;

    gripper->SetCurrentLimitTransient(GripperConfig::DEFAULT_CURRENT_A);
    osDelay(5);
    gripper->SetAngleWithVelocityLimit(openDeg - initPose.a[5], GripperConfig::GRIP_VEL_RPS);

    uint32_t tStart = HAL_GetTick();
    float lastDeg = currentJoints.a[5];
    GripResult result = GRIP_TIMEOUT;

    while ((HAL_GetTick() - tStart) < GripperConfig::GRIP_TIMEOUT_MS)
    {
        if (!IsEnabled())
        {
            result = GRIP_STOPPED;
            break;
        }
        osDelay(30);
        uint32_t aRev = gripper->angleRevision;
        gripper->UpdateAngle();
        uint32_t tw = HAL_GetTick();
        while (gripper->angleRevision == aRev && (HAL_GetTick() - tw) < 20)
            osDelay(1);
        lastDeg = currentJoints.a[5];

        if ((HAL_GetTick() - tStart) >= 100 &&
            (gripper->state == CtrlStepMotor::FINISH || fabsf(lastDeg - openDeg) <= 2.0f))
        {
            result = GRIP_OK;
            break;
        }
    }

    g_can_rx_verbose = prevVerbose;
    if (outDeg) *outDeg = lastDeg;
    return result;
}


/** 检查是否所有姿态关节（J1~J5）都已完成运动
 *  5 轴版：仅检查 jointsStateFlag bit1~bit5，不包含 J6 夹爪
 */
bool DummyRobot::IsMoving()
{
    return (jointsStateFlag & 0b0111110) != 0b0111110;
}


bool DummyRobot::IsEnabled()
{
    return isEnabled;
}


/** 设置命令模式 */
void DummyRobot::SetCommandMode(uint32_t _mode)
{
    if (_mode < COMMAND_TARGET_POINT_SEQUENTIAL ||
        _mode > COMMAND_MOTOR_TUNING)
        return;

    commandMode = static_cast<CommandMode>(_mode);

    switch (commandMode)
    {
        case COMMAND_TARGET_POINT_SEQUENTIAL:
        case COMMAND_TARGET_POINT_INTERRUPTABLE:
            jointSpeedRatio = 1;
            SetJointAcceleration(DEFAULT_JOINT_ACCELERATION_LOW);
            break;
        case COMMAND_CONTINUES_TRAJECTORY:
            SetJointAcceleration(DEFAULT_JOINT_ACCELERATION_HIGH);
            jointSpeedRatio = 0.3;
            break;
        // ------ 电机调谐模式：命令由TuningHelper处理 ------
        case COMMAND_MOTOR_TUNING:
            break;
    }
}


// ======================== DummyHand 夹爪控制 ========================

/** 构造：初始化CAN帧头，DLC=8, 标准帧 */
DummyHand::DummyHand(CAN_HandleTypeDef* _hcan, uint8_t
_id) :
    nodeID(_id), hcan(_hcan)
{
    txHeader =
        {
            .StdId = 0,
            .ExtId = 0,
            .IDE = CAN_ID_STD,
            .RTR = CAN_RTR_DATA,
            .DLC = 8,
            .TransmitGlobalTime = DISABLE
        };
}


/** 设置夹爪角度（0~30度，0=闭合，30=全开）
 *  CAN功能码: 0x02, 节点ID: 7
 */
void DummyHand::SetAngle(float _angle)
{
    if (_angle > 30)_angle = 30;
    if (_angle < 0)_angle = 0;

    uint8_t mode = 0x02;
    txHeader.StdId = 7 << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_angle;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 设置夹爪最大电流（0~1A）
 *  CAN功能码: 0x01, 节点ID: 7
 *  @param _val 电流限制（A），0=释放
 */
void DummyHand::SetMaxCurrent(float _val)
{
    if (_val > 1)_val = 1;
    if (_val < 0)_val = 0;

    uint8_t mode = 0x01;
    txHeader.StdId = 7 << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 使能/失能夹爪：使能时恢复最大电流，失能时电流设为0 */
void DummyHand::SetEnable(bool _enable)
{
    if (_enable)
        SetMaxCurrent(maxCurrent);
    else
        SetMaxCurrent(0);
}


// ======================== CommandHandler 命令处理 ========================

/** 向FIFO中推送命令字符串
 *  @return 剩余空间大小，0xFF=失败
 */
uint32_t DummyRobot::CommandHandler::Push(const std::string &_cmd)
{
    osStatus_t status = osMessageQueuePut(commandFifo, _cmd.c_str(), 0U, 0U);
    if (status == osOK)
        return osMessageQueueGetSpace(commandFifo);

    return 0xFF; // failed
}


/** 紧急停止：立即广播失能断力，清空命令队列 */
void DummyRobot::CommandHandler::EmergencyStop()
{
    context->SetEnable(false);
    ClearFifo();
}


/** 从FIFO中获取命令字符串
 *  @param timeout 等待超时（ms）
 */
std::string DummyRobot::CommandHandler::Pop(uint32_t timeout)
{
    osStatus_t status = osMessageQueueGet(commandFifo, strBuffer, nullptr, timeout);

    return std::string{strBuffer};
}


/** 获取FIFO剩余空间 */
uint32_t DummyRobot::CommandHandler::GetSpace()
{
    return osMessageQueueGetSpace(commandFifo);
}


void DummyRobot::RefreshOnlineAngles()
{
    extern volatile bool g_can_rx_verbose;
    bool prevVerbose = g_can_rx_verbose;
    g_can_rx_verbose = false;

    for (int j = 1; j <= 6; j++)
    {
        motorJ[j]->UpdateAngle();
        osDelay(5);
    }
    osDelay(40);

    g_can_rx_verbose = prevVerbose;
}

static void ReplyCommandResult(const char* msg)
{
    if (usbStreamOutputPtr) Respond(*usbStreamOutputPtr, "%s", msg);
    if (uart4StreamOutputPtr) Respond(*uart4StreamOutputPtr, "%s", msg);
    if (uart1StreamOutputPtr) Respond(*uart1StreamOutputPtr, "%s\r\n", msg);
}

static const char* WaitMotionFinish(DummyRobot* ctx, uint8_t sentMask, uint32_t timeoutMs = 30000)
{
    if (sentMask == 0)
        return "error no motors online";

    extern volatile bool g_can_rx_verbose;
    bool prevVerbose = g_can_rx_verbose;
    g_can_rx_verbose = false;

    osDelay(100); // 等待驱动器进入 STATE_RUNNING，避开 0ms 旧 FINISH 误判

    uint32_t revBefore[6] = {0};
    uint32_t settledSince[6] = {0};
    uint8_t settledCount[6] = {0};
    uint8_t doneMask = 0;

    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeoutMs)
    {
        if (!ctx->IsEnabled())
            break;

        for (int j = 1; j <= 6; j++)
        {
            if (sentMask & (1U << (j - 1)))
            {
                revBefore[j - 1] = ctx->motorJ[j]->angleRevision;
                ctx->motorJ[j]->UpdateAngle();
                osDelay(2);
            }
        }
        osDelay(40);

        if (!ctx->IsEnabled())
            break;

        for (int j = 1; j <= 6; j++)
        {
            int idx = j - 1;
            uint8_t bit = static_cast<uint8_t>(1U << idx);
            if (!(sentMask & bit) || (doneMask & bit))
                continue;

            bool fresh = (ctx->motorJ[j]->angleRevision != revBefore[idx]);
            if (!fresh)
            {
                settledCount[idx] = 0;
                settledSince[idx] = 0;
                continue;
            }

            float cur = ctx->currentJoints.a[idx];
            float tgt = ctx->targetJoints.a[idx];
            if (!isfinite(cur) || !isfinite(tgt))
            {
                settledCount[idx] = 0;
                settledSince[idx] = 0;
                continue;
            }
            float err = fabsf(cur - tgt);

            // 判据 1：驱动器报 FINISH 且误差 <= 1.5°
            if (ctx->motorJ[j]->state == CtrlStepMotor::FINISH && err <= 1.5f)
            {
                doneMask |= bit;
                continue;
            }

            // 判据 2：重力过载/堵转兜底（误差 <= 0.8° 持续 >= 150ms 且至少 3 个新样本）
            if (err <= 0.8f)
            {
                if (settledCount[idx] == 0)
                    settledSince[idx] = HAL_GetTick();
                if (settledCount[idx] < 255)
                    settledCount[idx]++;
                if (settledCount[idx] >= 3 && (HAL_GetTick() - settledSince[idx]) >= 150)
                {
                    doneMask |= bit;
                }
            }
            else
            {
                settledCount[idx] = 0;
                settledSince[idx] = 0;
            }
        }

        if ((doneMask & sentMask) == sentMask)
            break;
    }

    g_can_rx_verbose = prevVerbose;
    ctx->UpdateJointPose6D();

    if (!ctx->IsEnabled())
        return "stopped";
    if ((doneMask & sentMask) == sentMask)
        return "ok";

    printf("[Motion] timeout sent=0x%02X done=0x%02X\r\n", sentMask, doneMask);
    for (int j = 1; j <= 6; j++)
    {
        uint8_t bit = static_cast<uint8_t>(1U << (j - 1));
        if ((sentMask & bit) && !(doneMask & bit))
        {
            uint32_t age = ctx->motorJ[j]->lastRxTick ? (HAL_GetTick() - ctx->motorJ[j]->lastRxTick) : 0UL;
            printf("[Motion] J%d cur=%.2f tgt=%.2f state=%d age=%lums\r\n",
                   j,
                   ctx->currentJoints.a[j - 1],
                   ctx->targetJoints.a[j - 1],
                   static_cast<int>(ctx->motorJ[j]->state),
                   age);
        }
    }
    return "error motion timeout";
}

/** 解析并执行单条命令
 *
 *  命令格式（根据命令模式）：
 *  - 关节空间：>j1,j2,j3,j4,j5,j6[,speed] 或 &j1,j2,j3,j4,j5,j6[,speed]
 *  - 笛卡尔空间：@x,y,z,a,b,c[,speed]
 *  - 顺序模式：等待运动完成后才回复"ok"
 *  - 可打断模式：不等待，立即回复"ok"
 *
 *  @return FIFO剩余空间
 */
uint32_t DummyRobot::CommandHandler::ParseCommand(const std::string &_cmd)
{
    if (context->commandMode == COMMAND_MOTOR_TUNING)
        return osMessageQueueGetSpace(commandFifo);

    bool isJointCmd = (_cmd[0] == '>' || _cmd[0] == '&');
    bool isCartCmd = (_cmd[0] == '@');
    if (!isJointCmd && !isCartCmd)
        return osMessageQueueGetSpace(commandFifo);

    if (!context->IsEnabled())
    {
        ReplyCommandResult("error not enabled");
        return osMessageQueueGetSpace(commandFifo);
    }

    context->RefreshOnlineAngles();

    if (context->OnlineCount() == 0)
    {
        ReplyCommandResult("error no motors online");
        return osMessageQueueGetSpace(commandFifo);
    }

    bool ok = false;
    float vals[6] = {0};
    float speed = 0;
    int argNum = 0;

    if (isJointCmd)
    {
        const char* fmt = (_cmd[0] == '>') ? ">%f,%f,%f,%f,%f,%f,%f" : "&%f,%f,%f,%f,%f,%f,%f";
        argNum = sscanf(_cmd.c_str(), fmt, vals, vals + 1, vals + 2, vals + 3, vals + 4, vals + 5, &speed);
        if (argNum == 7)
            context->SetJointSpeed(speed);
        if (argNum == 6 || argNum == 7)
            ok = context->MoveJ(vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]);
    }
    else
    {
        argNum = sscanf(_cmd.c_str(), "@%f,%f,%f,%f,%f,%f,%f", vals, vals + 1, vals + 2, vals + 3, vals + 4, vals + 5, &speed);
        if (argNum == 7)
            context->SetJointSpeed(speed);
        if (argNum == 6 || argNum == 7)
            ok = context->MoveL(vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]);
    }

    if (!ok)
    {
        ReplyCommandResult("error limit/ik");
        return osMessageQueueGetSpace(commandFifo);
    }

    printf("[Move] online=%d/6 target=%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
           context->OnlineCount(),
           context->targetJoints.a[0], context->targetJoints.a[1],
           context->targetJoints.a[2], context->targetJoints.a[3],
           context->targetJoints.a[4], context->targetJoints.a[5]);
    uint8_t sentMask = 0;
    context->MoveJoints(context->targetJoints, &sentMask);

    if (context->commandMode == COMMAND_TARGET_POINT_SEQUENTIAL ||
        context->commandMode == COMMAND_CONTINUES_TRAJECTORY)
    {
        ReplyCommandResult(WaitMotionFinish(context, sentMask));
    }
    else
    {
        ReplyCommandResult("ok");
    }

    return osMessageQueueGetSpace(commandFifo);
}


/** 清空命令FIFO队列 */
void DummyRobot::CommandHandler::ClearFifo()
{
    osMessageQueueReset(commandFifo);
}


// ======================== TuningHelper 电机调谐 ========================

/** 设置调谐标志位
 *  bit0~bit5 分别对应J1~J6，1=该关节参与调谐
 */
void DummyRobot::TuningHelper::SetTuningFlag(uint8_t _flag)
{
    tuningFlag = _flag;
}


/** 调谐定时更新：生成正弦波激励信号
 *  angle(t) = amplitude * sin(2π * frequency * t)
 *  @param _timeMillis 距上次调用的时间间隔（ms）
 */
void DummyRobot::TuningHelper::Tick(uint32_t _timeMillis)
{
    time += PI * 2 * frequency * (float) _timeMillis / 1000.0f;
    float delta = amplitude * sinf(time);

    for (int i = 1; i <= 6; i++)
        if (tuningFlag & (1 << (i - 1)))
            context->motorJ[i]->SetAngle(delta);
}


/** 设置调谐正弦波的频率和幅值
 *  @param _freq 频率（Hz），范围 0.1~5
 *  @param _amp 幅值（度），范围 1~50
 */
void DummyRobot::TuningHelper::SetFreqAndAmp(float _freq, float _amp)
{
    if (_freq > 5)_freq = 5;
    else if (_freq < 0.1) _freq = 0.1;
    if (_amp > 50)_amp = 50;
    else if (_amp < 1) _amp = 1;

    frequency = _freq;
    amplitude = _amp;
}
