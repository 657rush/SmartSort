/**
 * @file interface_can.cpp
 * @brief CAN总线通信接口实现 - 零配置节点ID协商、心跳机制、CAN消息收发
 *
 * 零配置节点ID协商机制
 * -------------------------------
 *
 * 心跳消息：包含8字节唯一序列号的消息。
 * 常规消息：非心跳消息。
 *
 * 所有节点必须遵守以下四条规则：
 *
 * a) 节点在以下任一条件满足时，必须认为某个节点ID已被占用（被其他节点）：
 *      - 在最近1秒内收到（非自发的）带有该节点ID的心跳消息
 *      - 在最近1秒内尝试发送带有该节点ID的心跳消息但失败（未收到ACK）
 *
 * b) 如果节点在最近1秒内没有成功发送带有某节点ID的心跳消息，
 *    则节点不得认为该节点ID已分配给自己。
 *
 * c) 节点不得发送带有已被占用节点ID的心跳消息。
 *
 * d) 节点不得发送带有未分配给自己的节点ID的常规消息。
 *
 * 硬件分配
 * -------------------
 *   RX FIFO0:
 *       - 过滤器组0：心跳消息
 */

//#include "common_inc.h"
#include <stm32f4xx_hal.h>
#include <cmsis_os.h>
#include "interface_can.hpp"

// CAN TX 健壮性配置
#define CAN_TX_TIMEOUT_MS   50    // 单帧信号量等待超时（ms）
#define CAN_TX_MAX_RETRY    3     // 失败重试次数

// 在can.c中定义的外部CAN句柄
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/** @brief CAN1通信上下文 */
CAN_context can1Ctx;

/** @brief CAN2通信上下文 */
CAN_context can2Ctx;

/** @brief 当前活跃的CAN上下文指针 */
static CAN_context* ctxs = nullptr;

/** @brief 接收帧头（用于中断回调中暂存） */
static CAN_RxHeaderTypeDef headerRx;

/** @brief 接收数据缓冲区（用于中断回调中暂存） */
static uint8_t data[8];


/**
 * @brief 根据CAN HAL句柄获取对应的CAN通信上下文
 * @param hcan CAN HAL句柄
 * @return 对应的CAN_context指针，如果未找到则返回nullptr
 */
struct CAN_context* get_can_ctx(CAN_HandleTypeDef* hcan)
{
    if (hcan->Instance == CAN1)
        return &can1Ctx;
    else if (hcan->Instance == CAN2)
        return &can2Ctx;
    else
        return nullptr;
}

/**
 * @brief 启动CAN通信服务
 *
 * 初始化CAN外设：配置过滤器、启动CAN、激活中断通知。
 * 过滤器配置为接收所有消息（ID和掩码均为0）。
 *
 * @param hcan CAN外设基地址（CAN1或CAN2）
 * @return true表示成功，false表示失败
 */
bool StartCanServer(CAN_TypeDef* hcan)
{
    if (hcan == CAN1)
    {
        ctxs = &can1Ctx;
        ctxs->handle = &hcan1;
    } else if (hcan == CAN2)
    {
        ctxs = &can2Ctx;
        ctxs->handle = &hcan2;
    } else
        return false; // 不匹配任何CAN外设，返回失败

    HAL_StatusTypeDef status;

    ctxs->node_id = 0;
//    ctxs->serial_number = serialNumber;
    osSemaphoreDef(sem_send_heartbeat);
    ctxs->sem_send_heartbeat = osSemaphoreNew(1, 0, osSemaphore(sem_send_heartbeat));

    //// 配置CAN过滤器
    // 过滤器组0：接收所有消息（ID和掩码均为0，即不过滤）
    CAN_FilterTypeDef sFilterConfig = {
        .FilterIdHigh = 0x0000,
        .FilterIdLow = 0x0000,
        .FilterMaskIdHigh = 0x0000,
        .FilterMaskIdLow = 0x0000,
        .FilterFIFOAssignment = CAN_RX_FIFO0,
        .FilterBank = 0,
        .FilterMode = CAN_FILTERMODE_IDMASK,
        .FilterScale = CAN_FILTERSCALE_16BIT, // two 16-bit filters
        .FilterActivation = ENABLE,
        .SlaveStartFilterBank = 0
    };
    status = HAL_CAN_ConfigFilter(ctxs->handle, &sFilterConfig);
    if (status != HAL_OK)
        return false;

    // 启动CAN外设
    status = HAL_CAN_Start(ctxs->handle);
    if (status != HAL_OK)
        return false;

    // 激活CAN中断通知
    status = HAL_CAN_ActivateNotification(ctxs->handle,
                                          CAN_IT_TX_MAILBOX_EMPTY |
                                          CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING |
                                          CAN_IT_RX_FIFO0_FULL | CAN_IT_RX_FIFO1_FULL |
                                          CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_RX_FIFO1_OVERRUN |
                                          CAN_IT_WAKEUP | CAN_IT_SLEEP_ACK |
                                          CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
                                          CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE |
                                          CAN_IT_ERROR);
    if (status != HAL_OK)
        return false;

    return true;
}

/**
 * @brief CAN发送完成回调处理
 *
 * 当某个邮箱发送完成时，释放对应CAN总线的发送信号量。
 *
 * @param hcan CAN HAL句柄
 * @param mailbox_idx 邮箱编号
 */
void tx_complete_callback(CAN_HandleTypeDef* hcan, uint8_t mailbox_idx)
{
//    printf("[CAN] Tx complete: hcan=CAN%d, mailbox=%u\r\n",
//           (hcan->Instance == CAN1) ? 1 : 2, mailbox_idx);

    if (hcan->Instance == CAN1)
        osSemaphoreRelease(sem_can1_tx);
    else if (hcan->Instance == CAN2)
        osSemaphoreRelease(sem_can2_tx);
}

/**
 * @brief CAN发送中止回调处理
 *
 * 当某个邮箱发送被中止时，递增对应的中止计数。
 *
 * @param hcan CAN HAL句柄
 * @param mailbox_idx 邮箱编号
 */
void tx_aborted_callback(CAN_HandleTypeDef* hcan, uint8_t mailbox_idx)
{
    if (!get_can_ctx(hcan))
        return;
    get_can_ctx(hcan)->TxMailboxAbortCallbackCnt++;
}

/**
 * @brief CAN发送错误处理
 * @param ctx CAN上下文
 * @param mailbox_idx 邮箱编号
 */
void tx_error(CAN_context* ctx, uint8_t mailbox_idx)
{
}

// ====== HAL CAN发送邮箱完成回调函数 ======

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef* hcan)
{ tx_complete_callback(hcan, 0); }

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef* hcan)
{ tx_complete_callback(hcan, 1); }

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef* hcan)
{ tx_complete_callback(hcan, 2); }

// ====== HAL CAN发送邮箱中止回调函数 ======

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef* hcan)
{ tx_aborted_callback(hcan, 0); }

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef* hcan)
{ tx_aborted_callback(hcan, 1); }

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef* hcan)
{ tx_aborted_callback(hcan, 2); }

// ====== HAL CAN接收FIFO回调函数 ======

/**
 * @brief RX FIFO0消息待处理回调
 *
 * 当RX FIFO0中有消息到达时被调用。
 * 读取消息并调用OnCanMessage进行处理。
 *
 * @param hcan CAN HAL句柄
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    CAN_context* ctx = get_can_ctx(hcan);
    if (!ctx) return;
    ctx->received_msg_cnt++;

    HAL_StatusTypeDef status = HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &headerRx, data);
    if (status != HAL_OK)
    {
        ctx->unexpected_errors++;
        return;
    }

    OnCanMessage(ctx, &headerRx, data);
}

void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef* hcan)
{ if (get_can_ctx(hcan)) get_can_ctx(hcan)->RxFifo0FullCallbackCnt++; }

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan)
{ if (get_can_ctx(hcan)) get_can_ctx(hcan)->RxFifo1MsgPendingCallbackCnt++; }

void HAL_CAN_RxFifo1FullCallback(CAN_HandleTypeDef* hcan)
{ if (get_can_ctx(hcan)) get_can_ctx(hcan)->RxFifo1FullCallbackCnt++; }

void HAL_CAN_SleepCallback(CAN_HandleTypeDef* hcan)
{ if (get_can_ctx(hcan)) get_can_ctx(hcan)->SleepCallbackCnt++; }

void HAL_CAN_WakeUpFromRxMsgCallback(CAN_HandleTypeDef* hcan)
{ if (get_can_ctx(hcan)) get_can_ctx(hcan)->WakeUpFromRxMsgCallbackCnt++; }

/**
 * @brief CAN错误回调处理
 *
 * 处理所有CAN错误类型：
 *   - 仲裁丢失（ALST）：重新请求发送
 *   - 发送错误（TERR）：调用tx_error处理
 *   - 其他错误：计入意外错误计数
 *
 * @param hcan CAN HAL句柄
 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* hcan)
{
    CAN_context* ctx = get_can_ctx(hcan);
    if (!ctx) return;
    volatile uint32_t original_error = hcan->ErrorCode;
    (void) original_error;

    // 处理邮箱0的发送错误
    if (hcan->ErrorCode & HAL_CAN_ERROR_TX_ALST0)
    {
        // 仲裁丢失：重新请求发送
        SET_BIT(hcan->Instance->sTxMailBox[0].TIR, CAN_TI0R_TXRQ);
        hcan->ErrorCode &= ~HAL_CAN_ERROR_TX_ALST0;
    } else if (hcan->ErrorCode & HAL_CAN_ERROR_TX_TERR0)
    {
        // 发送错误（如无ACK）
        tx_error(ctx, 0);
        hcan->ErrorCode &= ~HAL_CAN_ERROR_EWG;
        hcan->ErrorCode &= ~HAL_CAN_ERROR_ACK;
        hcan->ErrorCode &= ~HAL_CAN_ERROR_TX_TERR0;
    }

    // 处理邮箱1的发送错误
    if (hcan->ErrorCode & HAL_CAN_ERROR_TX_ALST1)
    {
        SET_BIT(hcan->Instance->sTxMailBox[1].TIR, CAN_TI1R_TXRQ);
        hcan->ErrorCode &= ~HAL_CAN_ERROR_TX_ALST1;
    } else if (hcan->ErrorCode & HAL_CAN_ERROR_TX_TERR1)
    {
        tx_error(ctx, 1);
        hcan->ErrorCode &= ~HAL_CAN_ERROR_EWG;
        hcan->ErrorCode &= ~HAL_CAN_ERROR_ACK;
        hcan->ErrorCode &= ~HAL_CAN_ERROR_TX_TERR1;
    }

    // 处理邮箱2的发送错误
    if (hcan->ErrorCode & HAL_CAN_ERROR_TX_ALST2)
    {
        SET_BIT(hcan->Instance->sTxMailBox[2].TIR, CAN_TI2R_TXRQ);
        hcan->ErrorCode &= ~HAL_CAN_ERROR_TX_ALST2;
    } else if (hcan->ErrorCode & HAL_CAN_ERROR_TX_TERR2)
    {
        tx_error(ctx, 2);
        hcan->ErrorCode &= ~HAL_CAN_ERROR_EWG;
        hcan->ErrorCode &= ~HAL_CAN_ERROR_ACK;
        hcan->ErrorCode &= ~HAL_CAN_ERROR_TX_TERR2;
    }

    if (hcan->ErrorCode)
        ctx->unexpected_errors++;
}

/**
 * @brief 通过CAN总线发送消息
 *
 * 带超时+重试的发送封装：最多重试 3 次，每次等待信号量 50ms。
 * 解决了原版 osWaitForever 在无 ACK 时永久死锁的问题。
 *
 * @param canCtx CAN上下文
 * @param txData 发送数据缓冲区
 * @param txHeader CAN发送帧头
 */
void CanSendMessage(CAN_context* canCtx, uint8_t* txData, CAN_TxHeaderTypeDef* txHeader)
{
    osSemaphoreId_t sem = nullptr;
    if (canCtx->handle->Instance == CAN1)
        sem = sem_can1_tx;
    else if (canCtx->handle->Instance == CAN2)
        sem = sem_can2_tx;
    else
        return;

    for (int retry = 0; retry < CAN_TX_MAX_RETRY; retry++) {
        osStatus sem_status = osSemaphoreAcquire(sem, CAN_TX_TIMEOUT_MS);
        if (sem_status != osOK) {
            printf("[CAN] TX semaphore timeout (StdId=0x%03X, retry=%d/%d)\r\n",
                   txHeader->StdId, retry + 1, CAN_TX_MAX_RETRY);
            continue;
        }
        if (HAL_CAN_AddTxMessage(canCtx->handle, txHeader, txData,
                                 &canCtx->last_heartbeat_mailbox) != HAL_OK) {
            printf("[CAN] AddTxMessage failed (StdId=0x%03X, retry=%d/%d)\r\n",
                   txHeader->StdId, retry + 1, CAN_TX_MAX_RETRY);
            osSemaphoreRelease(sem);   // 失败必须释放信号量，否则永久死锁
            osDelay(1);
            continue;
        }
        return;   // 成功塞入邮箱
    }
    printf("[CAN] TX FAILED after %d retries (StdId=0x%03X)\r\n",
           CAN_TX_MAX_RETRY, txHeader->StdId);
}

