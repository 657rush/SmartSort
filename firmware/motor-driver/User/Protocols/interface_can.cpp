/**
 * @file interface_can.cpp
 * @brief CAN 通信协议实现文件（零阻塞 ISR 版本）
 *
 * 保持与主控/桥接协议兼容，所有接收解包均使用 memcpy 从局部 _data 缓冲区读取，
 * 所有响应均写入局部 txBuf[8] 并经 CAN_SendFromISR() 非阻塞发送。
 */

#include "interface_can.h"
#include "common_inc.h"
#include "configurations.h"
#include <cstring>

extern Motor motor;
extern EncoderCalibrator encoderCalibrator;

static uint8_t GetMinDlcForCmd(uint8_t cmd, bool* known)
{
    *known = true;
    switch (cmd)
    {
        case 0x02:
        case 0x15:
        case 0x21:
        case 0x22:
        case 0x23:
        case 0x24:
        case 0x25:
        case 0x7E:
        case 0x7F:
            return 0U;

        case 0x01:
        case 0x03:
        case 0x04:
            return 4U;

        case 0x05:
        case 0x11:
        case 0x12:
        case 0x13:
        case 0x14:
        case 0x16:
        case 0x17:
        case 0x18:
        case 0x19:
        case 0x1A:
        case 0x1B:
            return 5U;

        case 0x06:
        case 0x07:
            return 8U;

        default:
            *known = false;
            return 0U;
    }
}

static void SendCanReplyFromISR(uint8_t replyCmd, const uint8_t txBuf[8])
{
    CAN_TxHeaderTypeDef hdr = {
        .StdId = (((uint32_t)boardConfig.canNodeId & 0x0FU) << 7U) | (replyCmd & 0x7FU),
        .ExtId = 0x00U,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 8U,
        .TransmitGlobalTime = DISABLE
    };
    (void)CAN_SendFromISR(&hdr, txBuf);
}

void OnReceivedCANCommand(uint8_t _cmd, const uint8_t* _data, uint32_t _len)
{
    bool known = false;
    uint8_t minDlc = GetMinDlcForCmd(_cmd, &known);
    if (!known)
        return;

    if (!_data || _len < minDlc)
    {
        g_canStats.rx_dlc_drop++;
        return;
    }

    float fVal = 0.0f;
    float fVal2 = 0.0f;
    uint32_t uVal = 0U;
    int32_t iVal = 0;

    switch (_cmd)
    {
    /*=======================================================================
     *                        电机控制命令 (0x01-0x07)
     *=======================================================================*/

        case 0x01:  // Enable Motor
            std::memcpy(&uVal, _data, sizeof(uVal));
            motor.requestMode = (uVal == 1U) ? MODE_COMMAND_VELOCITY : MODE_STOP;
            break;

        case 0x02:  // Do Calibration
            encoderCalibrator.isTriggered = true;
            break;

        case 0x03:  // Set Current SetPoint (A)
            std::memcpy(&fVal, _data, sizeof(fVal));
            if (motor.modeRunning != MODE_COMMAND_CURRENT)
                motor.SetCtrlMode(MODE_COMMAND_CURRENT);
            motor.SetCurrentSetPoint((int32_t)(fVal * 1000.0f));
            break;

        case 0x04:  // Set Velocity SetPoint (rps)
            std::memcpy(&fVal, _data, sizeof(fVal));
            motor.motionParams.ratedVelocity = boardConfig.velocityLimit;
            if (motor.modeRunning != MODE_COMMAND_VELOCITY)
                motor.SetCtrlMode(MODE_COMMAND_VELOCITY);
            motor.SetVelocitySetPoint((int32_t)(fVal * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS));
            break;

        case 0x05:  // Set Position (turns) + optional ACK flag (_data[4])
            std::memcpy(&fVal, _data, sizeof(fVal));
            motor.motionParams.ratedVelocity = boardConfig.velocityLimit;
            if (motor.modeRunning != MODE_COMMAND_POSITION)
                motor.SetCtrlMode(MODE_COMMAND_POSITION);
            motor.SetPositionSetPoint((int32_t)(fVal * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS));

            if (_data[4])
            {
                uint8_t txBuf[8] = {0};
                float pos = motor.GetPosition();
                std::memcpy(txBuf, &pos, sizeof(pos));
                txBuf[4] = (motor.state == STATE_FINISH) ? 1U : 0U;
                SendCanReplyFromISR(0x23U, txBuf);
            }
            break;

        case 0x06:  // Set Position with Time (turns, s)
            std::memcpy(&fVal, _data, sizeof(fVal));
            std::memcpy(&fVal2, _data + 4, sizeof(fVal2));
            if (motor.modeRunning != MODE_COMMAND_POSITION)
                motor.SetCtrlMode(MODE_COMMAND_POSITION);
            motor.SetPositionSetPointWithTime(
                (int32_t)(fVal * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS),
                fVal2);
            {
                uint8_t txBuf[8] = {0};
                float pos = motor.GetPosition();
                std::memcpy(txBuf, &pos, sizeof(pos));
                txBuf[4] = (motor.state == STATE_FINISH) ? 1U : 0U;
                SendCanReplyFromISR(0x23U, txBuf);
            }
            break;

        case 0x07:  // Set Position with Velocity-Limit (turns, rps)
            std::memcpy(&fVal, _data, sizeof(fVal));
            std::memcpy(&fVal2, _data + 4, sizeof(fVal2));
            if (motor.modeRunning != MODE_COMMAND_POSITION)
            {
                motor.motionParams.ratedVelocity = boardConfig.velocityLimit;
                motor.SetCtrlMode(MODE_COMMAND_POSITION);
            }
            motor.motionParams.ratedVelocity = (int32_t)(fVal2 * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
            motor.SetPositionSetPoint((int32_t)(fVal * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS));
            {
                uint8_t txBuf[8] = {0};
                float pos = motor.GetPosition();
                std::memcpy(txBuf, &pos, sizeof(pos));
                txBuf[4] = (motor.state == STATE_FINISH) ? 1U : 0U;
                SendCanReplyFromISR(0x23U, txBuf);
            }
            break;

    /*=======================================================================
     *                      EEPROM 配置命令 (0x11-0x1B)
     *=======================================================================*/

        case 0x11:  // Set Node-ID (ignored at runtime; DIP switches govern ID & HW filter)
            break;

        case 0x12:  // Set Current-Limit (A)
            std::memcpy(&fVal, _data, sizeof(fVal));
            motor.motionParams.ratedCurrent = (int32_t)(fVal * 1000.0f);
            boardConfig.currentLimit = motor.motionParams.ratedCurrent;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x13:  // Set Velocity-Limit (rps)
            std::memcpy(&fVal, _data, sizeof(fVal));
            motor.motionParams.ratedVelocity = (int32_t)(fVal * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
            boardConfig.velocityLimit = motor.motionParams.ratedVelocity;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x14:  // Set Acceleration (rps/s)
            std::memcpy(&fVal, _data, sizeof(fVal));
            fVal = fVal * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
            motor.motionParams.ratedVelocityAcc = (int32_t)fVal;
            motor.motionPlanner->velocityTracker->SetVelocityAcc((int32_t)fVal);
            motor.motionPlanner->positionTracker->SetVelocityAcc((int32_t)fVal);
            boardConfig.velocityAcc = motor.motionParams.ratedVelocityAcc;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x15:  // Apply Home-Position and Store to EEPROM
            motor.ApplyPosAsHomeOffset();
            boardConfig.encoderHomeOffset = motor.motionParams.encoderHomeOffset % MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
            boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x16:  // Set Auto-Enable
            std::memcpy(&uVal, _data, sizeof(uVal));
            boardConfig.enableMotorOnBoot = (uVal == 1U);
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x17:  // Set DCE Kp
            std::memcpy(&iVal, _data, sizeof(iVal));
            motor.controllerConfig.dce.kp = iVal;
            boardConfig.dce_kp = motor.controllerConfig.dce.kp;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x18:  // Set DCE Kv
            std::memcpy(&iVal, _data, sizeof(iVal));
            motor.controllerConfig.dce.kv = iVal;
            boardConfig.dce_kv = motor.controllerConfig.dce.kv;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x19:  // Set DCE Ki
            std::memcpy(&iVal, _data, sizeof(iVal));
            motor.controllerConfig.dce.ki = iVal;
            boardConfig.dce_ki = motor.controllerConfig.dce.ki;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x1A:  // Set DCE Kd
            std::memcpy(&iVal, _data, sizeof(iVal));
            motor.controllerConfig.dce.kd = iVal;
            boardConfig.dce_kd = motor.controllerConfig.dce.kd;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

        case 0x1B:  // Set Enable Stall-Protect
            std::memcpy(&uVal, _data, sizeof(uVal));
            motor.controllerConfig.stallProtectSwitch = (uVal == 1U);
            boardConfig.enableStallProtect = motor.controllerConfig.stallProtectSwitch;
            if (_data[4])
                boardConfig.configStatus = CONFIG_COMMIT;
            break;

    /*=======================================================================
     *                         查询命令 (0x21-0x25)
     *=======================================================================*/

        case 0x21:  // Get Current (A)
        {
            uint8_t txBuf[8] = {0};
            float cur = motor.GetFocCurrent();
            std::memcpy(txBuf, &cur, sizeof(cur));
            txBuf[4] = (motor.state == STATE_FINISH) ? 1U : 0U;
            SendCanReplyFromISR(0x21U, txBuf);
            break;
        }

        case 0x22:  // Get Velocity (rps)
        {
            uint8_t txBuf[8] = {0};
            float vel = motor.GetVelocity();
            std::memcpy(txBuf, &vel, sizeof(vel));
            txBuf[4] = (motor.state == STATE_FINISH) ? 1U : 0U;
            SendCanReplyFromISR(0x22U, txBuf);
            break;
        }

        case 0x23:  // Get Position (turns)
        {
            uint8_t txBuf[8] = {0};
            float pos = motor.GetPosition();
            std::memcpy(txBuf, &pos, sizeof(pos));
            txBuf[4] = (motor.state == STATE_FINISH) ? 1U : 0U;
            SendCanReplyFromISR(0x23U, txBuf);
            break;
        }

        case 0x24:  // Get Offset (subdivide steps)
        {
            uint8_t txBuf[8] = {0};
            int32_t offset = motor.motionParams.encoderHomeOffset;
            std::memcpy(txBuf, &offset, sizeof(offset));
            SendCanReplyFromISR(0x24U, txBuf);
            break;
        }

        case 0x25:  // Get Temperature (deg C)
        {
            uint8_t txBuf[8] = {0};
            float temp = boardConfig.motorTemperature;
            std::memcpy(txBuf, &temp, sizeof(temp));
            txBuf[4] = (boardConfig.enableTempWatch &&
                        boardConfig.motorTemperature > 80.0f) ? 1U : 0U;
            SendCanReplyFromISR(0x25U, txBuf);
            break;
        }

    /*=======================================================================
     *                         系统命令 (0x7E-0x7F)
     *=======================================================================*/

        case 0x7E:  // Erase Configs
            boardConfig.configStatus = CONFIG_RESTORE;
            break;

        case 0x7F:  // Reboot
            HAL_NVIC_SystemReset();
            break;

        default:
            break;
    }
}
