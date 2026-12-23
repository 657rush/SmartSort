#include "common_inc.h"
#include "dummy_robot.h"
#include <cmath>

extern DummyRobot dummy;

// CAN 收到帧时是否打印调试日志。默认关闭以防 ISR 阻塞，需要时再开启。
volatile bool g_can_rx_verbose = false;

void OnCanMessage(CAN_context* canCtx, CAN_RxHeaderTypeDef* rxHeader, uint8_t* data)
{
    // Common CAN message callback, uses ID 32~0x7FF.
    if (canCtx->handle->Instance == CAN1)
    {
        if (rxHeader->IDE != CAN_ID_STD || rxHeader->RTR != CAN_RTR_DATA || rxHeader->DLC > 8)
            return;

        uint8_t id = rxHeader->StdId >> 7; // 4Bits ID & 7Bits Msg
        uint8_t cmd = rxHeader->StdId & 0x7F; // 4Bits ID & 7Bits Msg
        if (id < 1 || id > 6)
            return;

        // 调试打印：显示接收到的CAN消息（默认关闭，避免在 ISR 中阻塞）
        extern volatile bool g_can_rx_verbose;
        if (g_can_rx_verbose)
            printf("[CAN-RX] id=%d cmd=0x%02X dlc=%d data=%02X%02X%02X%02X%02X%02X%02X%02X\r\n",
                   id, cmd, rxHeader->DLC,
                   data[0], data[1], data[2], data[3],
                   data[4], data[5], data[6], data[7]);

        /*----------------------- ↓ Add Your CAN1 Packet Protocol Here ↓ ------------------------*/
        switch (cmd)
        {
            case 0x21:
            {
                if (rxHeader->DLC < 4)
                    break;
                float cur = 0.0f;
                memcpy(&cur, data, sizeof(float));
                if (!isfinite(cur))
                    break;
                dummy.motorJ[id]->lastCurrent = cur;
                dummy.motorJ[id]->currentRevision++;
                break;
            }
            case 0x23:
            {
                if (rxHeader->DLC < 5)
                    break;
                float ang = 0.0f;
                memcpy(&ang, data, sizeof(float));
                if (!isfinite(ang))
                    break;
                dummy.motorJ[id]->UpdateAngleCallback(ang, data[4]);
                dummy.motorJ[id]->lastRxTick = HAL_GetTick();
                dummy.motorJ[id]->isOnline   = true;
                dummy.UpdateJointAnglesCallback();
                dummy.motorJ[id]->angleRevision++;
                break;
            }
            case 0x25:
            {
                if (rxHeader->DLC < 4)
                    break;
                uint32_t temp = 0;
                memcpy(&temp, data, sizeof(uint32_t));
                dummy.motorJ[id]->temperature = temp;
                dummy.motorJ[id]->lastRxTick = HAL_GetTick();
                dummy.motorJ[id]->isOnline   = true;
                break;
            }
            default:
                break;
        }

    } else if (canCtx->handle->Instance == CAN2)
    {
        /*----------------------- ↓ Add Your CAN2 Packet Protocol Here ↓ ------------------------*/
    }
    /*----------------------- ↑ Add Your Packet Protocol Here ↑ ------------------------*/
}