#include "common_inc.h"
#include "dummy_robot.h"

extern DummyRobot dummy;

// CAN 收到帧时是否打印调试日志。TRACE 采样时置 false，避免刷屏拖慢并干扰 UART。
volatile bool g_can_rx_verbose = true;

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
        uint8_t id = rxHeader->StdId >> 7; // 4Bits ID & 7Bits Msg
        uint8_t cmd = rxHeader->StdId & 0x7F; // 4Bits ID & 7Bits Msg

        // 调试打印：显示接收到的CAN消息（TRACE 模式下关闭，避免刷屏干扰采样）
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
                // 电流回包：data[0..3]=float A，data[4]=到位标志
                g_last_current = *(float*) (data);
                g_current_ready = true;
                if (sem_can1_rx) osSemaphoreRelease(sem_can1_rx);
                break;
            case 0x23:
                dummy.motorJ[id]->UpdateAngleCallback(*(float*) (data), data[4]);
                // 标记电机在线（在CAN-RX中断里写volatile原子字段，任务上下文读取安全）
                if (id >= 1 && id <= 6) {
                    dummy.motorJ[id]->lastRxTick = HAL_GetTick();
                    dummy.motorJ[id]->isOnline   = true;
                }
                // 通知等待 #GETJPOS_LIVE 的任务：角度回包到了
                if (sem_can1_rx) osSemaphoreRelease(sem_can1_rx);
                break;
            case 0x25:
                 memcpy(&dummy.motorJ[id]->temperature, data, sizeof(uint32_t));//(uint32_t) (data);
                if (id >= 1 && id <= 6) {
                    dummy.motorJ[id]->lastRxTick = HAL_GetTick();
                    dummy.motorJ[id]->isOnline   = true;
                }
                break;
            default:
                break;
        }

        dummy.UpdateJointAnglesCallback();

    } else if (canCtx->handle->Instance == CAN2)
    {
        /*----------------------- ↓ Add Your CAN2 Packet Protocol Here ↓ ------------------------*/
    }
    /*----------------------- ↑ Add Your Packet Protocol Here ↑ ------------------------*/
}