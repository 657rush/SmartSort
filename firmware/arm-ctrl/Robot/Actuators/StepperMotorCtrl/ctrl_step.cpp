/**
 * @file ctrl_step.cpp
 * @brief 步进电机 CAN 指令：每帧在发送任务中串行组帧，校验 ACK 后返回。
 *
 * StdId = (nodeID << 7) | mode；Data 为小端序。0x05 的 data[4] 请求 ACK，
 * 0x07 给同时限速的两帧数据。0x21 电流是 FOC 矢量的瞬时目标值，不是有效值。
 */

#include "ctrl_step.hpp"
#include "interface_can.hpp"
#include <cstring>

CtrlStepMotor::CtrlStepMotor(CAN_HandleTypeDef* _hcan, uint8_t _id, bool _inverse,
                             uint8_t _reduction, float _angleLimitMin, float _angleLimitMax) :
    nodeID(_id), hcan(_hcan), inverseDirection(_inverse), reduction(_reduction),
    angleLimitMin(_angleLimitMin), angleLimitMax(_angleLimitMax)
{
}

CanTxResult CtrlStepMotor::SendCommand(uint8_t mode, uint32_t value, bool commit)
{
    CAN_TxHeaderTypeDef hdr = {};
    hdr.StdId = (nodeID << 7) | mode;
    hdr.IDE = CAN_ID_STD;
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = 8;
    uint8_t buf[8] = {};
    memcpy(buf, &value, sizeof(value));
    if (commit)
        buf[4] = 1;
    const CanTxResult result = CanSendMessage(get_can_ctx(hcan), buf, &hdr);
    lastCommandResult = result;
    if ((mode & 0x7F) == 0x05 && buf[4] == 1 && result == CAN_TX_QUEUED)
        state = RUNNING;
    return result;
}

bool CtrlStepMotor::SetEnable(bool _enable)
{
    const CanTxResult result = SendCommand(0x01, _enable ? 1 : 0);
    if (result == CAN_TX_QUEUED)
        state = _enable ? FINISH : STOP;
    return result == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetEnableTemp(bool _enable)
{ return SendCommand(0x7D, _enable ? 1 : 0) == CAN_TX_QUEUED; }

bool CtrlStepMotor::DoCalibration()
{ return SendCommand(0x02, 0) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetCurrentSetPoint(float _val)
{
    uint32_t value;
    memcpy(&value, &_val, sizeof(value));
    return SendCommand(0x03, value) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetVelocitySetPoint(float _val)
{
    uint32_t value;
    memcpy(&value, &_val, sizeof(value));
    return SendCommand(0x04, value) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetPositionSetPoint(float _val)
{
    uint32_t value;
    memcpy(&value, &_val, sizeof(value));
    return SendCommand(0x05, value, true) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetPositionWithVelocityLimit(float _pos, float _vel)
{
    CAN_TxHeaderTypeDef hdr = {};
    hdr.StdId = (nodeID << 7) | 0x07;
    hdr.IDE = CAN_ID_STD;
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = 8;
    uint8_t buf[8];
    memcpy(buf, &_pos, sizeof(float));
    memcpy(buf + 4, &_vel, sizeof(float));
    return CanSendMessage(get_can_ctx(hcan), buf, &hdr) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetNodeID(uint32_t _id)
{ return SendCommand(0x11, _id, true) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetCurrentLimit(float _val)
{
    uint32_t value;
    memcpy(&value, &_val, sizeof(value));
    return SendCommand(0x12, value, true) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetVelocityLimit(float _val)
{
    uint32_t value;
    memcpy(&value, &_val, sizeof(value));
    return SendCommand(0x13, value, true) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::SetAcceleration(float _val)
{
    uint32_t value;
    memcpy(&value, &_val, sizeof(value));
    return SendCommand(0x14, value) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::ApplyPositionAsHome()
{ return SendCommand(0x15, 0) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetEnableOnBoot(bool _enable)
{ return SendCommand(0x16, _enable ? 1 : 0, true) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetEnableStallProtect(bool _enable)
{ return SendCommand(0x1B, _enable ? 1 : 0, true) == CAN_TX_QUEUED; }

bool CtrlStepMotor::Reboot()
{ return SendCommand(0x7F, 0) == CAN_TX_QUEUED; }

bool CtrlStepMotor::GetTemp(uint32_t& temperatureOut)
{
    temperatureOut = temperature;
    return SendCommand(0x25, 0) == CAN_TX_QUEUED;
}

bool CtrlStepMotor::EraseConfigs()
{ return SendCommand(0x7E, 0) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetAngle(float _angle)
{
    const float cmdAngle = inverseDirection ? -_angle : _angle;
    return SetPositionSetPoint(cmdAngle / 360.0f * static_cast<float>(reduction));
}

bool CtrlStepMotor::SetAngleWithVelocityLimit(float _angle, float _vel)
{
    const float cmdAngle = inverseDirection ? -_angle : _angle;
    return SetPositionWithVelocityLimit(cmdAngle / 360.0f * static_cast<float>(reduction), _vel);
}

bool CtrlStepMotor::UpdateAngle()
{ return SendCommand(0x23, 0) == CAN_TX_QUEUED; }

bool CtrlStepMotor::UpdateCurrent()
{ return SendCommand(0x21, 0) == CAN_TX_QUEUED; }

void CtrlStepMotor::UpdateAngleCallback(float _pos, bool _isFinished)
{
    state = _isFinished ? FINISH : RUNNING;
    const float deg = _pos / static_cast<float>(reduction) * 360.0f;
    angle = inverseDirection ? -deg : deg;
}

bool CtrlStepMotor::SetDceKp(int32_t _val)
{ return SendCommand(0x17, static_cast<uint32_t>(_val), true) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetDceKv(int32_t _val)
{ return SendCommand(0x18, static_cast<uint32_t>(_val), true) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetDceKi(int32_t _val)
{ return SendCommand(0x19, static_cast<uint32_t>(_val), true) == CAN_TX_QUEUED; }

bool CtrlStepMotor::SetDceKd(int32_t _val)
{ return SendCommand(0x1A, static_cast<uint32_t>(_val), true) == CAN_TX_QUEUED; }
