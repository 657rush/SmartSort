#include "ascii_processor.hpp"
#include "dummy_robot.h"
#include "freertos_inc.h"
#include "interface_can.hpp"
#include <cmath>
#include <cstring>

extern DummyRobot dummy;
extern volatile bool g_can_rx_verbose;

void OnUsbAsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    uint8_t  i;
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/
    if (_cmd[0] == '!' )
    {
        std::string s(_cmd);
        if (s.find("STOP") != std::string::npos)
        {
            dummy.SetEnable(false);
            dummy.commandHandler.ClearFifo();
            Respond(_responseChannel, "Stopped ok\r\n");
        } else if (s.find("START") != std::string::npos)
        {
            const bool enabled = dummy.SetEnable(true);
            Respond(_responseChannel, "%s", enabled ? "Started ok\r\n" : "error enable 6/6 tx\r\n");
        } else if (s.find("HOME") != std::string::npos)
        {
            dummy.Homing();
            Respond(_responseChannel, "Go home ok\r\n");
        } else if (s.find("CALIBRATION") != std::string::npos)
        {
            dummy.CalibrateHomeOffset();
            Respond(_responseChannel, "Calibrated ok\r\n");
        } else if (s.find("RESET") != std::string::npos)
        {
            dummy.Resting();
            Respond(_responseChannel, "Reset ok\r\n");
        } else if (s.find("DISABLE") != std::string::npos)
        {
            dummy.SetEnable(false);
            Respond(_responseChannel, "Disabled ok\r\n");
        }
    } else if (_cmd[0] == '#')
    {
        std::string s(_cmd);
        if (s.find("GETJPOS") != std::string::npos)
        {
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
                    dummy.currentJoints.a[0], dummy.currentJoints.a[1],
                    dummy.currentJoints.a[2], dummy.currentJoints.a[3],
                    dummy.currentJoints.a[4], dummy.currentJoints.a[5]);
        } else if (s.find("GETLPOS") != std::string::npos)
        {
            dummy.UpdateJointPose6D();
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
                    dummy.currentPose6D.X, dummy.currentPose6D.Y,
                    dummy.currentPose6D.Z, dummy.currentPose6D.A,
                    dummy.currentPose6D.B, dummy.currentPose6D.C);
        } else if (s.find("SET_DCE_KP") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KP %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKp(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KP [%lu]\r\n", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KP [%lu] is wrong\r\n", node, kp);
            }
        } else if (s.find("SET_DCE_KI") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KI %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKi(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KI [%lu]\r\n", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KI [%lu] is wrong\r\n", node, kp);
            }
        } else if (s.find("SET_DCE_KV") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KV %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKv(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KV [%lu]\r\n", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KV [%lu] is wrong\r\n", node, kp);
            }
        } else if (s.find("SET_DCE_KD") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KD %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKd(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KD [%lu]\r\n", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KD [%lu] is wrong\r\n", node, kp);
            }
        } else if (s.find("REBOOT") != std::string::npos)
        {
            uint32_t node;
            sscanf(_cmd, "#REBOOT %lu", &node);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->Reboot();
                Respond(_responseChannel, "ok REBOOT MOTOR [%lu]\r\n", node);
            }
            else {
                Respond(_responseChannel, "error REBOOT MOTOR [%lu] is wrong\r\n", node);
            }
        }else if (s.find("CMDMODE") != std::string::npos)
        {
            uint32_t mode;
            sscanf(_cmd, "#CMDMODE %lu", &mode);
            dummy.SetCommandMode(mode);
            Respond(_responseChannel, "ok Set command mode to [%lu]\r\n", mode);
        } else if (s.find("STATUS") != std::string::npos)
        {
            uint32_t now = HAL_GetTick();
            Respond(_responseChannel,
                    "ok M1:%s(%lums) M2:%s(%lums) M3:%s(%lums) "
                    "M4:%s(%lums) M5:%s(%lums) M6:%s(%lums) "
                    "EN:%d ONLINE:%d/6\r\n",
                    dummy.IsMotorOnline(1) ? "ON" : "OFF",
                    dummy.motorJ[1]->lastRxTick ? (now - dummy.motorJ[1]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(2) ? "ON" : "OFF",
                    dummy.motorJ[2]->lastRxTick ? (now - dummy.motorJ[2]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(3) ? "ON" : "OFF",
                    dummy.motorJ[3]->lastRxTick ? (now - dummy.motorJ[3]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(4) ? "ON" : "OFF",
                    dummy.motorJ[4]->lastRxTick ? (now - dummy.motorJ[4]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(5) ? "ON" : "OFF",
                    dummy.motorJ[5]->lastRxTick ? (now - dummy.motorJ[5]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(6) ? "ON" : "OFF",
                    dummy.motorJ[6]->lastRxTick ? (now - dummy.motorJ[6]->lastRxTick) : 0UL,
                    dummy.IsEnabled() ? 1 : 0,
                    dummy.OnlineCount());
        } else
            Respond(_responseChannel, "ok");
    } else if (_cmd[0] == '>' || _cmd[0] == '@' || _cmd[0] == '&')
    {
        uint32_t freeSize = dummy.commandHandler.Push(_cmd);
        Respond(_responseChannel, "%d\r\n", freeSize);
    }

/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}


void OnUart4AsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/
    if (_cmd[0] == '!' || !dummy.IsEnabled())
    {
        std::string s(_cmd);
        if (s.find("STOP") != std::string::npos)
        {
            dummy.SetEnable(false);
            dummy.commandHandler.ClearFifo();
            Respond(_responseChannel, "Stopped ok");
        } else if (s.find("START") != std::string::npos)
        {
            const bool enabled = dummy.SetEnable(true);
            Respond(_responseChannel, "%s", enabled ? "Started ok" : "error enable tx");
        } else if (s.find("HOME") != std::string::npos)
        {
            dummy.Homing();
            Respond(_responseChannel, "Started ok");
        } else if (s.find("CALIBRATION") != std::string::npos)
        {
            dummy.CalibrateHomeOffset();
            Respond(_responseChannel, "calibration ok");
        } else if (s.find("RESET") != std::string::npos)
        {
            dummy.Resting();
            Respond(_responseChannel, "Started ok");
        } else if (s.find("DISABLE") != std::string::npos)
        {
            dummy.SetEnable(false);
            Respond(_responseChannel, "Disabled ok");
        }
    } else if (_cmd[0] == '#')
    {
        std::string s(_cmd);
        if (s.find("GETJPOS") != std::string::npos)
        {
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f",
                    dummy.currentJoints.a[0], dummy.currentJoints.a[1],
                    dummy.currentJoints.a[2], dummy.currentJoints.a[3],
                    dummy.currentJoints.a[4], dummy.currentJoints.a[5]);
        } else if (s.find("GETLPOS") != std::string::npos)
        {
            dummy.UpdateJointPose6D();
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f",
                    dummy.currentPose6D.X, dummy.currentPose6D.Y,
                    dummy.currentPose6D.Z, dummy.currentPose6D.A,
                    dummy.currentPose6D.B, dummy.currentPose6D.C);
        } else if (s.find("CMDMODE") != std::string::npos)
        {
            uint32_t mode;
            sscanf(_cmd, "#CMDMODE %lu", &mode);
            dummy.SetCommandMode(mode);
            Respond(_responseChannel, "Set command mode to [%lu]", mode);
        } else if (s.find("STATUS") != std::string::npos)
        {
            uint32_t now = HAL_GetTick();
            Respond(_responseChannel,
                    "ok M1:%s(%lums) M2:%s(%lums) M3:%s(%lums) "
                    "M4:%s(%lums) M5:%s(%lums) M6:%s(%lums) EN:%d ONLINE:%d/6",
                    dummy.IsMotorOnline(1) ? "ON" : "OFF",
                    dummy.motorJ[1]->lastRxTick ? (now - dummy.motorJ[1]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(2) ? "ON" : "OFF",
                    dummy.motorJ[2]->lastRxTick ? (now - dummy.motorJ[2]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(3) ? "ON" : "OFF",
                    dummy.motorJ[3]->lastRxTick ? (now - dummy.motorJ[3]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(4) ? "ON" : "OFF",
                    dummy.motorJ[4]->lastRxTick ? (now - dummy.motorJ[4]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(5) ? "ON" : "OFF",
                    dummy.motorJ[5]->lastRxTick ? (now - dummy.motorJ[5]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(6) ? "ON" : "OFF",
                    dummy.motorJ[6]->lastRxTick ? (now - dummy.motorJ[6]->lastRxTick) : 0UL,
                    dummy.IsEnabled() ? 1 : 0,
                    dummy.OnlineCount());
        } else
            Respond(_responseChannel, "ok");
    } else if (_cmd[0] == '>' || _cmd[0] == '@' || _cmd[0] == '&')
    {
        uint32_t freeSize = dummy.commandHandler.Push(_cmd);
        Respond(_responseChannel, "%d", freeSize);
    }
/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}


void OnUart5AsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/

/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}


void OnUart1AsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    printf("[UART1-CMD] Received: '%s' (len=%lu)\r\n", _cmd, (unsigned long)_len);

    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/
    // 在失能拦截前单独放行 #APPLY_HOME / #REBOOT，确保断力按住折叠态即可写零点与重启
    if (_cmd[0] == '#')
    {
        std::string s_pre(_cmd);
        if (s_pre.find("APPLY_HOME") != std::string::npos)
        {
            uint32_t node = 99;
            if (sscanf(_cmd, "#APPLY_HOME %lu", &node) != 1 || node > 6)
            {
                Respond(_responseChannel, "error usage: #APPLY_HOME <0=all|1..6>\r\n");
                return;
            }
            if (node == 0)
            {
                dummy.DiscoverMotors();
                for (int i = 1; i <= 6; i++)
                    if (dummy.IsMotorOnline(i))
                        dummy.motorJ[i]->ApplyPositionAsHome();
                osDelay(200); // 等驱动板写入 Flash；失败帧单独列出
                int applied = 0;
                for (int i = 1; i <= 6; i++)
                    if (dummy.IsMotorOnline(i) && dummy.motorJ[i]->lastCommandResult == CAN_TX_QUEUED)
                        applied++;
                Respond(_responseChannel, "%s APPLY_HOME ALL (%d/6 confirmed) send #REBOOT or power-cycle to save\r\n",
                        applied == 6 ? "ok" : "error", applied);
            }
            else
            {
                const bool ack = dummy.motorJ[node]->ApplyPositionAsHome();
                osDelay(200);
                Respond(_responseChannel, "%s APPLY_HOME M[%lu]; send #REBOOT or power-cycle to save\r\n",
                        ack ? "ok" : "error", node);
            }
            return;
        }
        else if (s_pre.find("REBOOT") != std::string::npos)
        {
            Respond(_responseChannel, "ok REBOOTING motors + controller...\r\n");
            osDelay(50); // 确保串口把回包发完再复位
            dummy.Reboot();
            return;
        }
        else if (s_pre.find("CAN_STAT") != std::string::npos)
        {
            extern CAN_context can1Ctx;
            uint32_t esr = CAN1->ESR;
            uint32_t tec = (esr >> 16) & 0xFF;
            uint32_t rec = (esr >> 24) & 0xFF;
            Respond(_responseChannel,
                    "ok CAN1 tx=%lu txok=%lu tx_to=%lu tx_ack_to=%lu late_ok=%lu rx=%lu err=%d bof=%lu rx_ovr=%lu TEC=%lu REC=%lu\r\n",
                    (unsigned long)can1Ctx.tx_msg_cnt,
                    (unsigned long)can1Ctx.TxMailboxCompleteCallbackCnt,
                    (unsigned long)can1Ctx.tx_timeout_cnt,
                    (unsigned long)can1Ctx.tx_ack_timeout_cnt,
                    (unsigned long)can1Ctx.tx_late_ok_cnt,
                    (unsigned long)can1Ctx.received_msg_cnt,
                    can1Ctx.ErrorCallbackCnt,
                    (unsigned long)can1Ctx.bus_off_cnt,
                    (unsigned long)can1Ctx.rx_overrun_cnt,
                    (unsigned long)tec,
                    (unsigned long)rec);
            return;
        }
    }

    if (_cmd[0] == '!' || !dummy.IsEnabled())
    {
        std::string s(_cmd);
        if (s.find("STOP") != std::string::npos)
        {
            dummy.SetEnable(false);
            dummy.commandHandler.ClearFifo();
            Respond(_responseChannel, "Stopped ok\r\n");
        } else if (s.find("START") != std::string::npos)
        {
            const bool enabled = dummy.SetEnable(true);
            Respond(_responseChannel, "%s", enabled ? "Started ok\r\n" : "error enable 6/6 tx\r\n");
            return;
        } else if (s.find("HOME") != std::string::npos)
        {
            if (!dummy.IsEnabled())
            {
                Respond(_responseChannel, "error not enabled, send !START first\r\n");
            } else
            {
                dummy.commandHandler.Push(">0,0,90,0,0,0,15");
                Respond(_responseChannel, "ok HOMING -> L-Pose (0,0,90,0,0,0) speed=15\r\n");
            }
        } else if (s.find("CALIBRATION") != std::string::npos)
        {
            Respond(_responseChannel, "disabled in v1.1: fold arm to REST_POSE and use #APPLY_HOME 0 + #REBOOT\r\n");
        } else if (s.find("RESET") != std::string::npos)
        {
            if (!dummy.IsEnabled())
            {
                Respond(_responseChannel, "error not enabled, send !START first\r\n");
            } else
            {
                dummy.commandHandler.Push(">0,-73,180,0,0,0,15");
                Respond(_responseChannel, "ok RESETTING -> REST_POSE (0,-73,180,0,0,0) speed=15\r\n");
            }
        } else if (s.find("DISABLE") != std::string::npos)
        {
            dummy.SetEnable(false);
            Respond(_responseChannel, "Disabled ok\r\n");
        }
    } else if (_cmd[0] == '#')
    {
        std::string s(_cmd);
        if (s.find("TRACE") != std::string::npos)
        {
            uint32_t node = 5, dur_ms = 6000, period_ms = 4;
            float goal = 0.0f;
            sscanf(_cmd, "#TRACE %lu %lu %lu %f", &node, &dur_ms, &period_ms, &goal);
            if (node < 1 || node > 6) node = 5;
            if (period_ms < 1) period_ms = 1;
            Respond(_responseChannel, "trace start node=%lu dur=%lums period=%lums goal=%.2f\r\n",
                    node, dur_ms, period_ms, goal);

            CtrlStepMotor* motor = dummy.motorJ[node];
            // 先只暂停，不把采样误当成到位；退出时一定恢复原值（默认保持关闭）。
            const bool prevVerbose = g_can_rx_verbose;
            g_can_rx_verbose = false;
            const bool moveSent = goal <= -900.0f || motor->SetAngle(goal);
            const uint32_t t_start = HAL_GetTick();
            uint32_t t_next = t_start;
            while ((int32_t)(t_next - t_start) < (int32_t)dur_ms)
            {
                if ((int32_t)(HAL_GetTick() - t_next) < 0)
                {
                    osDelay(1);
                    continue;
                }
                t_next += period_ms;

                // 单播实际采样：只收指定节点、指定查询的本次新样本。
                volatile uint32_t& received = motor->jointRevision;
                uint32_t before = received;
                if (motor->UpdateAngle())
                {
                    const uint32_t deadline = HAL_GetTick() + 20;
                    while ((int32_t)(deadline - HAL_GetTick()) >= 0 && received == before)
                        osDelay(1);
                }
                const bool got = received != before;
                const float deg = motor->angle;
                if (got)  // 多处会查询/占位读取；只发布 ISR 已校验的样本。
                    dummy.UpdateJointAnglesCallback();
                const volatile float& curRaw = motor->lastCurrent;
                const volatile uint32_t& currentRx = motor->currentRevision;
                const uint32_t oldCur = currentRx;
                const uint32_t curStart = HAL_GetTick();
                if (motor->UpdateCurrent())
                {
                    while ((int32_t)(curStart + 20 - HAL_GetTick()) >= 0 && currentRx == oldCur)
                        osDelay(1);
                }
                const bool curOk = currentRx != oldCur && isfinite(curRaw);
                const float cur = curOk ? curRaw : 0.0f;
                printf("T,%lu,%d,%.4f,%.4f\r\n",
                       HAL_GetTick() - t_start, got ? 1 : 0, deg, cur);
                if (!moveSent)
                    printf("error trace tx goal\r\n");
                else if (!got || !curOk)
                    printf("T,%lu,%d,%.4f,%d\r\n",
                           HAL_GetTick() - t_start, got ? 1 : 0, deg, curOk ? 1 : 0);
            }
            g_can_rx_verbose = prevVerbose;
            Respond(_responseChannel, "trace end\r\n");
        } else if (s.find("GETJPOS_LIVE") != std::string::npos)
        {
            uint32_t node = 0;
            sscanf(_cmd, "#GETJPOS_LIVE %lu", &node);
            if (node < 1 || node > 6) node = 5;
            CtrlStepMotor* motor = dummy.motorJ[node];
            volatile uint32_t& received = motor->jointRevision;
            const uint32_t before = received;
            bool sent = motor->UpdateAngle();
            if (sent)
            {
                const uint32_t deadline = HAL_GetTick() + 40;
                while ((int32_t)(deadline - HAL_GetTick()) >= 0 && received == before)
                    osDelay(1);
            }
            const bool got = sent && received != before;
            if (got)
                dummy.UpdateJointAnglesCallback();
            // 旧缓存可能已经过期。超时只返回 got=0，不把它伪装成新读到的当前角度。
            Respond(_responseChannel, "ok %d %.3f %.3f %.3f %.3f %.3f %.3f\r\n",
                    got ? 1 : 0,
                    got ? dummy.currentJoints.a[0] : NAN, got ? dummy.currentJoints.a[1] : NAN,
                    got ? dummy.currentJoints.a[2] : NAN, got ? dummy.currentJoints.a[3] : NAN,
                    got ? dummy.currentJoints.a[4] : NAN, got ? dummy.currentJoints.a[5] : NAN);
        } else if (s.find("GETJPOS") != std::string::npos)
        {
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
                    dummy.currentJoints.a[0], dummy.currentJoints.a[1],
                    dummy.currentJoints.a[2], dummy.currentJoints.a[3],
                    dummy.currentJoints.a[4], dummy.currentJoints.a[5]);
        } else if (s.find("GETLPOS") != std::string::npos)
        {
            dummy.UpdateJointPose6D();
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
                    dummy.currentPose6D.X, dummy.currentPose6D.Y,
                    dummy.currentPose6D.Z, dummy.currentPose6D.A,
                    dummy.currentPose6D.B, dummy.currentPose6D.C);
        } else if (s.find("CMDMODE") != std::string::npos)
        {
            uint32_t mode;
            sscanf(_cmd, "#CMDMODE %lu", &mode);
            dummy.SetCommandMode(mode);
            Respond(_responseChannel, "Set command mode to [%lu]\r\n", mode);
        } else if (s.find("SET_ANGLE") != std::string::npos)
        {
            uint32_t node;
            float angle;
            sscanf(_cmd, "#SET_ANGLE %lu %f", &node, &angle);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetAngle(angle);
                Respond(_responseChannel, "%s MOTOR[%lu] ANGLE[%f]\r\n", dummy.motorJ[node]->lastCommandResult == CAN_TX_QUEUED ? "ok SET" : "error tx SET", node, angle);
            } else {
                Respond(_responseChannel, "error MOTOR[%lu] invalid\r\n", node);
            }
        } else if (s.find("SET_VEL") != std::string::npos)
        {
            uint32_t node;
            float velocity;
            sscanf(_cmd, "#SET_VEL %lu %f", &node, &velocity);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetVelocitySetPoint(velocity);
                Respond(_responseChannel, "ok SET MOTOR[%lu] VEL[%f] rps\r\n", node, velocity);
            } else {
                Respond(_responseChannel, "error MOTOR[%lu] invalid\r\n", node);
            }
        } else if (s.find("SET_DCE_KP") != std::string::npos)
        {
            uint32_t node, val;
            sscanf(_cmd, "#SET_DCE_KP %lu %lu", &node, &val);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetDceKp((int32_t) val);
                Respond(_responseChannel, "ok M[%lu] KP[%lu]\r\n", node, val);
            } else
                Respond(_responseChannel, "error node [%lu]\r\n", node);
        } else if (s.find("SET_DCE_KV") != std::string::npos)
        {
            uint32_t node, val;
            sscanf(_cmd, "#SET_DCE_KV %lu %lu", &node, &val);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetDceKv((int32_t) val);
                Respond(_responseChannel, "ok M[%lu] KV[%lu]\r\n", node, val);
            } else
                Respond(_responseChannel, "error node [%lu]\r\n", node);
        } else if (s.find("SET_DCE_KI") != std::string::npos)
        {
            uint32_t node, val;
            sscanf(_cmd, "#SET_DCE_KI %lu %lu", &node, &val);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetDceKi((int32_t) val);
                Respond(_responseChannel, "ok M[%lu] KI[%lu]\r\n", node, val);
            } else
                Respond(_responseChannel, "error node [%lu]\r\n", node);
        } else if (s.find("SET_DCE_KD") != std::string::npos)
        {
            uint32_t node, val;
            sscanf(_cmd, "#SET_DCE_KD %lu %lu", &node, &val);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetDceKd((int32_t) val);
                Respond(_responseChannel, "ok M[%lu] KD[%lu]\r\n", node, val);
            } else
                Respond(_responseChannel, "error node [%lu]\r\n", node);
        } else if (s.find("STATUS") != std::string::npos)
        {
            uint32_t now = HAL_GetTick();
            Respond(_responseChannel,
                    "ok M1:%s(%lums) M2:%s(%lums) M3:%s(%lums) "
                    "M4:%s(%lums) M5:%s(%lums) M6:%s(%lums) "
                    "EN:%d ONLINE:%d/6\r\n",
                    dummy.IsMotorOnline(1) ? "ON" : "OFF",
                    dummy.motorJ[1]->lastRxTick ? (now - dummy.motorJ[1]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(2) ? "ON" : "OFF",
                    dummy.motorJ[2]->lastRxTick ? (now - dummy.motorJ[2]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(3) ? "ON" : "OFF",
                    dummy.motorJ[3]->lastRxTick ? (now - dummy.motorJ[3]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(4) ? "ON" : "OFF",
                    dummy.motorJ[4]->lastRxTick ? (now - dummy.motorJ[4]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(5) ? "ON" : "OFF",
                    dummy.motorJ[5]->lastRxTick ? (now - dummy.motorJ[5]->lastRxTick) : 0UL,
                    dummy.IsMotorOnline(6) ? "ON" : "OFF",
                    dummy.motorJ[6]->lastRxTick ? (now - dummy.motorJ[6]->lastRxTick) : 0UL,
                    dummy.IsEnabled() ? 1 : 0,
                    dummy.OnlineCount());
        } else
            Respond(_responseChannel, "ok\r\n");
    } else if (_cmd[0] == '>' || _cmd[0] == '@' || _cmd[0] == '&')
    {
        uint32_t freeSize = dummy.commandHandler.Push(_cmd);
        Respond(_responseChannel, "%d\r\n", freeSize);
    }
/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}
