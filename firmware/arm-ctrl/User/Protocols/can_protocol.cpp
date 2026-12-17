#include "common_inc.h"
#include "dummy_robot.h"

extern DummyRobot dummy;

// CAN 收到帧时是否打印调试日志。默认关闭以防 ISR 阻塞，需要时再开启。
volatile bool g_can_rx_verbose = false;

// 最近一次 0x21 电流回包（A）
volatile float g_last_current = 0.0f;
volatile bool  g_current_ready = false;

// Used for response CAN message.
static CAN_TxHeaderTypeDef txHeader =
    {
        .StdId = 0,
        .ExtId = 0,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 8,
        .TransmitGlobalTime = DISABLE
    };

void OnCanMessage(CAN_context* canCtx, CAN_RxHeaderTypeDef* rxHeader, uint8_t* data)
{
    // Common CAN message callback, uses ID 32~0x7FF.
    if (canCtx->handle->Instance == CAN1)
    {
        if (rxHeader->IDE != CAN_ID_STD || rxHeader->RTR != CAN_RTR_DATA)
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
                if (rxHeader->DLC < 5)
                    break;
                // 电流回包：data[0..3]=float A，data[4]=到位标志
                float cur = 0.0f;
                memcpy(&cur, data, sizeof(float));
                g_last_current = cur;
                g_current_ready = true;
                if (sem_can1_rx) osSemaphoreRelease(sem_can1_rx);
                break;
            }
            case 0x23:
            {
                if (rxHeader->DLC < 5)
                    break;
                float ang = 0.0f;
                memcpy(&ang, data, sizeof(float));
                dummy.motorJ[id]->UpdateAngleCallback(ang, data[4]);
                // 标记电机在线（在CAN-RX中断里写volatile原子字段，任务上下文读取安全）
                dummy.motorJ[id]->lastRxTick = HAL_GetTick();
                dummy.motorJ[id]->isOnline   = true;
                // 通知等待 #GETJPOS_LIVE 的任务：角度回包到了
                if (sem_can1_rx) osSemaphoreRelease(sem_can1_rx);
                dummy.UpdateJointAnglesCallback();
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