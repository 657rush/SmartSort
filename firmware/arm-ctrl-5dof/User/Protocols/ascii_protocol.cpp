#include "ascii_processor.hpp"
#include "dummy_robot.h"
#include "freertos_inc.h"
#include "gripper_config.h"
#include "interface_can.hpp"

extern DummyRobot dummy;

void OnUsbAsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    uint8_t  i;
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/
    if (_cmd[0] == '!' )
    {
        std::string s(_cmd);
        if (s.find("STOP") != std::string::npos)
        {
            dummy.commandHandler.EmergencyStop();
            Respond(_responseChannel, "Stopped ok\r\n");
        } else if (s.find("START") != std::string::npos)
        {
            dummy.SetEnable(true);
            Respond(_responseChannel, "Started ok\r\n");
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
            dummy.RefreshOnlineAngles();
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
            dummy.commandHandler.EmergencyStop();
            Respond(_responseChannel, "Stopped ok");
        } else if (s.find("START") != std::string::npos)
        {
            dummy.SetEnable(true);
            Respond(_responseChannel, "Started ok");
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
            dummy.RefreshOnlineAngles();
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
                int applied = 0;
                // 5 轴版：#APPLY_HOME 0 仅标定姿态轴 J1~J5，不覆盖夹爪 J6 零点
                for (int i = 1; i <= 5; i++)
                {
                    if (dummy.IsMotorOnline(i))
                    {
                        dummy.motorJ[i]->ApplyPositionAsHome();
                        osDelay(10);
                        applied++;
                    }
                }
                osDelay(200); // 等待驱动板主循环将 encoderHomeOffset 写入 Flash
                if (applied == 0)
                    Respond(_responseChannel, "warn APPLY_HOME ARM J1-J5: 0/5 motors online!\r\n");
                else
                    Respond(_responseChannel, "ok APPLY_HOME ARM J1-J5 (%d/5 online) saved (J6 untouched, use #APPLY_HOME 6)\r\n", applied);
            }
            else
            {
                dummy.motorJ[node]->ApplyPositionAsHome();
                osDelay(200);
                Respond(_responseChannel, "ok APPLY_HOME M[%lu] saved, send #REBOOT or power-cycle\r\n", node);
            }
            return;
        }
        else if (s_pre.find("GRIP_CFG") != std::string::npos)
        {
            Respond(_responseChannel,
                    "ok GRIP_CFG ZERO=CLOSED(0deg) W_MAX=%.1fmm MAX_OPEN=%.1f L_GRIP=%.1fmm TOTAL_WRIST=%.1fmm\r\n",
                    GripperConfig::OPEN_WIDTH_MM,
                    GripperConfig::MAX_OPEN_DEG,
                    GripperConfig::LENGTH_MM,
                    GripperConfig::TOTAL_WRIST_M * 1000.0f);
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
                    "ok CAN1 tx=%lu rx=%lu err=%d bof=%lu tx_to=%lu rx_ovr=%lu TEC=%lu REC=%lu\r\n",
                    (unsigned long)can1Ctx.tx_msg_cnt,
                    (unsigned long)can1Ctx.received_msg_cnt,
                    can1Ctx.ErrorCallbackCnt,
                    (unsigned long)can1Ctx.bus_off_cnt,
                    (unsigned long)can1Ctx.tx_timeout_cnt,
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
            dummy.commandHandler.EmergencyStop();
            Respond(_responseChannel, "Stopped ok\r\n");
        } else if (s.find("START") != std::string::npos)
        {
            dummy.SetEnable(true);
            Respond(_responseChannel, "Started ok\r\n");
        } else if (s.find("HOME") != std::string::npos)
        {
            if (!dummy.IsEnabled())
            {
                Respond(_responseChannel, "error not enabled, send !START first\r\n");
            } else
            {
                dummy.commandHandler.Push(">0,0,90,0,0,0,15");
                Respond(_responseChannel, "ok HOMING -> L-Pose (0,0,90,0,0) speed=15 (J6 held)\r\n");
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
                Respond(_responseChannel, "ok RESETTING -> REST_POSE (0,-73,180,0,0) speed=15 (J6 held)\r\n");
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
            // #TRACE <node> <ms> <period_ms> <angle>
            // 在板内按固定周期连问角度并把每个样本打成一行 CSV，
            // 采样率只受 CAN 往返限制（1~2ms），不受 UART 阻塞影响。
            uint32_t node = 5, dur_ms = 6000, period_ms = 4;
            float goal = 0.0f;
            sscanf(_cmd, "#TRACE %lu %lu %lu %f", &node, &dur_ms, &period_ms, &goal);
            if (node < 1 || node > 6) node = 5;
            if (period_ms < 1) period_ms = 1;

            Respond(_responseChannel, "trace start node=%lu dur=%lums period=%lums goal=%.2f\r\n",
                    node, dur_ms, period_ms, goal);

            extern volatile bool g_can_rx_verbose;
            bool prevVerbose = g_can_rx_verbose;
            g_can_rx_verbose = false;   // 采样期间关掉 CAN 日志刷屏

            // 先把目标角发下去触发运动（本任务随后阻塞，收不到后续命令）
            if (goal > -900.0f)
                dummy.motorJ[node]->SetAngle(goal);

            CtrlStepMotor* motor = dummy.motorJ[node];
            uint32_t t_start = HAL_GetTick();
            uint32_t t_next  = t_start;

            while ((HAL_GetTick() - t_start) < dur_ms)
            {
                // 到点才发查询，避免把 CAN 打满
                uint32_t now = HAL_GetTick();
                if ((int32_t)(now - t_next) < 0) { osDelay(1); continue; }
                t_next += period_ms;

                uint32_t revBefore = motor->angleRevision;
                motor->UpdateAngle();
                uint32_t t_wait = HAL_GetTick();
                while (motor->angleRevision == revBefore && (HAL_GetTick() - t_wait) < 20)
                    osDelay(1);
                bool got = (motor->angleRevision != revBefore);
                float deg = motor->angle;

                // 顺便问一次电流（震动体现在电流纹波上，位置编码器看不见）
                uint32_t curRevBefore = motor->currentRevision;
                motor->UpdateCurrent();
                t_wait = HAL_GetTick();
                while (motor->currentRevision == curRevBefore && (HAL_GetTick() - t_wait) < 20)
                    osDelay(1);
                float cur = (motor->currentRevision != curRevBefore) ? motor->lastCurrent : 0.0f;

                printf("T,%lu,%d,%.4f,%.4f\r\n", HAL_GetTick() - t_start, got ? 1 : 0, deg, cur);
            }
            g_can_rx_verbose = prevVerbose;    // 恢复日志
            Respond(_responseChannel, "trace end\r\n");
        } else if (s.find("GETJPOS_LIVE") != std::string::npos)
        {
            // 单播给目标节点问一次角度，阻塞等回包，再答。解决 #GETJPOS 读缓存。
            uint32_t node = 0;
            sscanf(_cmd, "#GETJPOS_LIVE %lu", &node);
            if (node < 1 || node > 6) node = 5;

            uint32_t revBefore = dummy.motorJ[node]->angleRevision;
            dummy.motorJ[node]->UpdateAngle();
            uint32_t t_wait = HAL_GetTick();
            while (dummy.motorJ[node]->angleRevision == revBefore && (HAL_GetTick() - t_wait) < 40)
                osDelay(1);
            bool got = (dummy.motorJ[node]->angleRevision != revBefore);

            Respond(_responseChannel, "ok %d %.3f %.3f %.3f %.3f %.3f %.3f\r\n",
                    got ? 1 : 0,
                    dummy.currentJoints.a[0], dummy.currentJoints.a[1],
                    dummy.currentJoints.a[2], dummy.currentJoints.a[3],
                    dummy.currentJoints.a[4], dummy.currentJoints.a[5]);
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
        } else if (s.find("GRIP_WIDTH") != std::string::npos)
        {
            float widthMm = 0.0f;
            float curA = GripperConfig::DEFAULT_GRIP_CUR_A;
            int n = sscanf(_cmd, "#GRIP_WIDTH %f %f", &widthMm, &curA);
            if (n < 1)
            {
                Respond(_responseChannel, "error usage: #GRIP_WIDTH <width_mm> [current_A]\r\n");
            }
            else
            {
                float targetDeg = GripperConfig::WidthMmToDeg(widthMm);
                float endDeg = 0.0f, endCur = 0.0f;
                DummyRobot::GripResult r = dummy.Grip(targetDeg, curA, &endDeg, &endCur);
                if (r == DummyRobot::GRIP_OK)
                    Respond(_responseChannel, "ok GRIP_OK deg=%.1f cur=%.2fA width=%.1fmm\r\n",
                            endDeg, endCur, GripperConfig::DegToWidthMm(endDeg));
                else if (r == DummyRobot::GRIP_EMPTY)
                    Respond(_responseChannel, "ok GRIP_EMPTY deg=%.1f cur=%.2fA\r\n", endDeg, endCur);
                else
                    Respond(_responseChannel, "error GRIP code=%d deg=%.1f cur=%.2fA\r\n", (int)r, endDeg, endCur);
            }
        } else if (s.find("GRIP") != std::string::npos)
        {
            // 0°=闭合抵住，#GRIP 默认向 0° 限流闭合
            float targetDeg = 0.0f;
            float curA = GripperConfig::DEFAULT_GRIP_CUR_A;
            sscanf(_cmd, "#GRIP %f %f", &targetDeg, &curA);
            float endDeg = 0.0f, endCur = 0.0f;
            DummyRobot::GripResult r = dummy.Grip(targetDeg, curA, &endDeg, &endCur);
            if (r == DummyRobot::GRIP_OK)
                Respond(_responseChannel, "ok GRIP_OK deg=%.1f cur=%.2fA width=%.1fmm\r\n",
                        endDeg, endCur, GripperConfig::DegToWidthMm(endDeg));
            else if (r == DummyRobot::GRIP_EMPTY)
                Respond(_responseChannel, "ok GRIP_EMPTY deg=%.1f cur=%.2fA\r\n", endDeg, endCur);
            else
                Respond(_responseChannel, "error GRIP code=%d deg=%.1f cur=%.2fA\r\n", (int)r, endDeg, endCur);
        } else if (s.find("RELEASE") != std::string::npos)
        {
            // 默认张开至 MAX_OPEN_DEG (4160°)
            float openDeg = GripperConfig::MAX_OPEN_DEG;
            sscanf(_cmd, "#RELEASE %f", &openDeg);
            float endDeg = 0.0f;
            DummyRobot::GripResult r = dummy.Release(openDeg, &endDeg);
            if (r == DummyRobot::GRIP_OK)
                Respond(_responseChannel, "ok RELEASE deg=%.1f width=%.1fmm\r\n",
                        endDeg, GripperConfig::DegToWidthMm(endDeg));
            else
                Respond(_responseChannel, "error RELEASE code=%d deg=%.1f\r\n", (int)r, endDeg);
        } else if (s.find("SET_ANGLE") != std::string::npos)
        {
            uint32_t node;
            float angle;
            sscanf(_cmd, "#SET_ANGLE %lu %f", &node, &angle);
            if (node >= 1 && node <= 6) {
                dummy.motorJ[node]->SetAngle(angle);
                Respond(_responseChannel, "ok SET MOTOR[%lu] ANGLE[%f]\r\n", node, angle);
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
            dummy.RefreshOnlineAngles();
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
