/**
 * @file ctrl_step.cpp
 * @brief 步进电机CAN总线控制类实现
 *
 * 实现所有CAN控制指令的帧组装和发送。
 *
 * CAN协议帧格式：
 * - StdId: (nodeID << 7) | mode（功能码）
 * - Data: 8字节，float或int32_t的二进制表示（小端序）
 * - Data[4] = 1 表示需要保存到驱动器EEPROM
 *
 * 常用功能码速查：
 * | mode | 功能 |
 * |------|------|
 * | 0x01 | 使能/失能 |
 * | 0x02 | 执行校准 |
 * | 0x03 | 设置电流 |
 * | 0x04 | 设置速度 |
 * | 0x05 | 设置位置 |
 * | 0x07 | 设置位置+速度限制 |
 * | 0x11 | 设置节点ID |
 * | 0x12 | 设置电流限制 |
 * | 0x13 | 设置速度限制 |
 * | 0x14 | 设置加速度 |
 * | 0x15 | 当前位置设为原点 |
 * | 0x16 | 上电自启使能 |
 * | 0x17-0x1A | DCE Kp/Kv/Ki/Kd |
 * | 0x1B | 堵转保护使能 |
 * | 0x23 | 查询角度 |
 * | 0x25 | 查询温度 |
 * | 0x7D | 温度保护使能 |
 * | 0x7E | 擦除配置 |
 * | 0x7F | 重启 |
 */

#include "ctrl_step.hpp"
#include "communication.hpp"
#include <cstring>

/** 构造函数：初始化CAN帧头模板
 *  CAN帧头配置：
 *  - 标准ID帧（IDE = CAN_ID_STD）
 *  - 数据帧（RTR = CAN_RTR_DATA）
 *  - 8字节数据长度（DLC = 8）
 *  - 每次发送前动态修改StdId
 */
CtrlStepMotor::CtrlStepMotor(CAN_HandleTypeDef* _hcan, uint8_t _id, bool _inverse,
                             uint8_t _reduction, float _angleLimitMin, float _angleLimitMax) :
    nodeID(_id), hcan(_hcan), inverseDirection(_inverse), reduction(_reduction),
    angleLimitMin(_angleLimitMin), angleLimitMax(_angleLimitMax)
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

// ======================== 基础控制指令 ========================

/** 使能/失能电机 (mode=0x01)
 *  Data[0:3] = 1(使能) 或 0(失能)
 */
void CtrlStepMotor::SetEnable(bool _enable)
{
    state = _enable ? FINISH : STOP;

    uint8_t mode = 0x01;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    uint32_t val = _enable ? 1 : 0;
    memcpy(buf, &val, sizeof(uint32_t));

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}

/** 使能/失能温度保护 (mode=0x7D) */
void CtrlStepMotor::SetEnableTemp(bool _enable)
{
    uint8_t mode = 0x7d;
    txHeader.StdId = nodeID << 7 | mode;

    // Int to Bytes
    uint32_t val = _enable ? 1 : 0;
    auto* b = (unsigned char*) &val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

/** 执行电机校准，寻找零位 (mode=0x02) */
void CtrlStepMotor::DoCalibration()
{
    uint8_t mode = 0x02;
    txHeader.StdId = nodeID << 7 | mode;

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

// ======================== 设定点控制指令 ========================

/** 设置电流设定点，进入电流环模式 (mode=0x03)
 *  Data[0:3] = 电流值(float)
 */
void CtrlStepMotor::SetCurrentSetPoint(float _val)
{
    state = RUNNING;

    uint8_t mode = 0x03;
    txHeader.StdId = nodeID << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

/** 设置速度设定点，进入速度环模式 (mode=0x04)
 *  Data[0:3] = 速度值(float)
 */
void CtrlStepMotor::SetVelocitySetPoint(float _val)
{
    state = RUNNING;

    uint8_t mode = 0x04;
    txHeader.StdId = nodeID << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

/** 设置位置设定点，进入位置环模式 (mode=0x05)
 *  Data[0:3] = 位置值(float), Data[4] = 1(需要ACK)
 */
void CtrlStepMotor::SetPositionSetPoint(float _val)
{
    uint8_t mode = 0x05;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    memcpy(buf, &_val, sizeof(float));
    buf[4] = 1; // Need ACK

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}

/** 设置位置设定点并限制最大速度 (mode=0x07)
 *  Data[0:3] = 位置值(float), Data[4:7] = 速度限制(float)
 */
void CtrlStepMotor::SetPositionWithVelocityLimit(float _pos, float _vel)
{
    uint8_t mode = 0x07;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    memcpy(buf, &_pos, sizeof(float));
    memcpy(buf + 4, &_vel, sizeof(float));

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}

// ======================== 配置指令（需保存到EEPROM） ========================

/** 设置CAN节点ID (mode=0x11)
 *  Data[0:3] = 新ID(int32), Data[4] = 1(保存到EEPROM)
 */
void CtrlStepMotor::SetNodeID(uint32_t _id)
{
    uint8_t mode = 0x11;
    txHeader.StdId = nodeID << 7 | mode;

    // Int to Bytes
    auto* b = (unsigned char*) &_id;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

/** 设置电流限制 (mode=0x12)
 *  Data[0:3] = 电流限制值(float), Data[4] = 1(保存到EEPROM)
 */
void CtrlStepMotor::SetCurrentLimit(float _val)
{
    uint8_t mode = 0x12;
    txHeader.StdId = nodeID << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

/** 设置速度限制 (mode=0x13)
 *  Data[0:3] = 速度限制值(float), Data[4] = 1(保存到EEPROM)
 */
void CtrlStepMotor::SetVelocityLimit(float _val)
{
    uint8_t mode = 0x13;
    txHeader.StdId = nodeID << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

/** 设置加速度 (mode=0x14)
 *  Data[0:3] = 加速度值(float), Data[4] = 0(不保存到EEPROM)
 */
void CtrlStepMotor::SetAcceleration(float _val)
{
    uint8_t mode = 0x14;
    txHeader.StdId = nodeID << 7 | mode;

    // Float to Bytes
    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 0; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}

// ======================== 特殊功能指令 ========================

/** 将当前位置设为原点 (mode=0x15) */
void CtrlStepMotor::ApplyPositionAsHome()
{
    uint8_t mode = 0x15;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}

/** 设置上电自动使能 (mode=0x16)
 *  Data[0:3] = 1(使能) 或 0(失能), Data[4] = 1(保存到EEPROM)
 */
void CtrlStepMotor::SetEnableOnBoot(bool _enable)
{
    uint8_t mode = 0x16;
    txHeader.StdId = nodeID << 7 | mode;

    // Int to Bytes
    uint32_t val = _enable ? 1 : 0;
    auto* b = (unsigned char*) &val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 设置堵转保护使能 (mode=0x1B)
 *  Data[0:3] = 1(使能) 或 0(失能), Data[4] = 1(保存到EEPROM)
 */
void CtrlStepMotor::SetEnableStallProtect(bool _enable)
{
    uint8_t mode = 0x1B;
    txHeader.StdId = nodeID << 7 | mode;

    uint32_t val = _enable ? 1 : 0;
    auto* b = (unsigned char*) &val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 重启驱动器 (mode=0x7F) */
void CtrlStepMotor::Reboot()
{
    uint8_t mode = 0x7f;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}

/** 查询驱动器温度 (mode=0x25)
 *  @return 温度值（由CAN接收回调更新）
 */
uint32_t CtrlStepMotor::GetTemp()
{
    uint8_t mode = 0x25;
    txHeader.StdId = nodeID << 7 | mode;

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
    return temperature;
}

/** 擦除驱动器EEPROM配置 (mode=0x7E) */
void CtrlStepMotor::EraseConfigs()
{
    uint8_t mode = 0x7e;
    txHeader.StdId = nodeID << 7 | mode;

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


// ======================== 角度换算与回调 ========================

/** 设置目标角度（度）→ 转换为电机步数后发送
 *  换算公式: stepMotorCnt = angle / 360 * reduction
 *  @param _angle 目标角度（度）
 */
void CtrlStepMotor::SetAngle(float _angle)
{
    _angle = inverseDirection ? -_angle : _angle;
    float stepMotorCnt = _angle / 360.0f * (float) reduction;
    SetPositionSetPoint(stepMotorCnt);
}


/** 设置目标角度并限制速度
 *  @param _angle 目标角度（度）
 *  @param _vel 最大速度限制
 */
void CtrlStepMotor::SetAngleWithVelocityLimit(float _angle, float _vel)
{
    _angle = inverseDirection ? -_angle : _angle;
    float stepMotorCnt = _angle / 360.0f * (float) reduction;
    SetPositionWithVelocityLimit(stepMotorCnt, _vel);
}


/** 请求更新当前角度 (mode=0x23)
 *  发送CAN查询帧，结果由UpdateAngleCallback异步接收
 */
void CtrlStepMotor::UpdateAngle()
{
    uint8_t mode = 0x23;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}


/** 请求更新当前电流 (mode=0x21)
 *  发送CAN查询帧，结果由 OnCanMessage 的 0x21 分支写入全局变量
 */
void CtrlStepMotor::UpdateCurrent()
{
    uint8_t mode = 0x21;
    CAN_TxHeaderTypeDef hdr = txHeader;
    hdr.StdId = (nodeID << 7) | mode;
    uint8_t buf[8] = {0};

    CanSendMessage(get_can_ctx(hcan), buf, &hdr);
}


/** 角度更新回调（由CAN接收中断调用）
 *  将电机步数转换为角度，考虑减速比和方向反转
 *  换算公式: angle = pos / reduction * 360
 *  @param _pos 驱动器返回的位置值（电机步数）
 *  @param _isFinished 是否已完成运动
 */
void CtrlStepMotor::UpdateAngleCallback(float _pos, bool _isFinished)
{
    state = _isFinished ? FINISH : RUNNING;

    float tmp = _pos / (float) reduction * 360;
    angle = inverseDirection ? -tmp : tmp;
}


// ======================== DCE PID参数配置 ========================

/** 设置DCE位置环比例增益 Kp (mode=0x17)
 *  @param _val Kp值(int32)，保存到EEPROM
 */
void CtrlStepMotor::SetDceKp(int32_t _val)
{
    uint8_t mode = 0x17;
    txHeader.StdId = nodeID << 7 | mode;

    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 设置DCE速度环比例增益 Kv (mode=0x18)
 *  @param _val Kv值(int32)，保存到EEPROM
 */
void CtrlStepMotor::SetDceKv(int32_t _val)
{
    uint8_t mode = 0x18;
    txHeader.StdId = nodeID << 7 | mode;

    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 设置DCE积分增益 Ki (mode=0x19)
 *  @param _val Ki值(int32)，保存到EEPROM
 */
void CtrlStepMotor::SetDceKi(int32_t _val)
{
    uint8_t mode = 0x19;
    txHeader.StdId = nodeID << 7 | mode;

    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}


/** 设置DCE微分增益 Kd (mode=0x1A)
 *  @param _val Kd值(int32)，保存到EEPROM
 */
void CtrlStepMotor::SetDceKd(int32_t _val)
{
    uint8_t mode = 0x1A;
    txHeader.StdId = nodeID << 7 | mode;

    auto* b = (unsigned char*) &_val;
    for (int i = 0; i < 4; i++)
        canBuf[i] = *(b + i);
    canBuf[4] = 1; // Need save to EEPROM or not

    CanSendMessage(get_can_ctx(hcan), canBuf, &txHeader);
}
