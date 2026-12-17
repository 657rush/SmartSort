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
#include "task.h"
#include <cstring>

// CAN TX 健壮性配置
#define CAN_TX_QUEUE_TIMEOUT_MS 100  // 与旧 tx_mutex 的等待上限相同
#define CAN_TX_ACK_TIMEOUT_MS   50   // 覆盖一次在途帧在 AutoRetransmission 下的 TXOK 等待

struct CanTxRequest
{
    CAN_TxHeaderTypeDef header;
    uint8_t data[8];
};

static constexpr uint32_t CAN_TX_REQUEST = 1U << 0;
static constexpr uint32_t CAN_TX_DONE = 1U << 1;
static constexpr uint32_t CAN_TX_PRIORITY = 1U << 2;
static CanTxRequest txRequest;  // 由 tx_mutex 串行访问
static osThreadId_t txTask;
static volatile bool txArmed = false;

// 在can.c中定义的外部CAN句柄
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/** @brief CAN1通信上下文 */
CAN_context can1Ctx;

/** @brief CAN2通信上下文 */
CAN_context can2Ctx;

/** @brief 当前活跃的CAN上下文指针 */
static CAN_context* ctxs = nullptr;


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
    if (hcan == CAN1 && !txArmed)
        return false;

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

    // 激活CAN中断通知（移除 CAN_IT_LAST_ERROR_CODE 防止总线毛刺触发 SCE 中断风暴）
    status = HAL_CAN_ActivateNotification(ctxs->handle,
                                          CAN_IT_TX_MAILBOX_EMPTY |
                                          CAN_IT_RX_FIFO0_MSG_PENDING |
                                          CAN_IT_RX_FIFO0_FULL |
                                          CAN_IT_RX_FIFO0_OVERRUN |
                                          CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
                                          CAN_IT_BUSOFF |
                                          CAN_IT_ERROR);
    if (status != HAL_OK)
        return false;

    return true;
}

extern "C" bool CanStartTransmit(void)
{
    if (!txArmed)
    {
        can1Ctx.tx_mutex = osMutexNew(nullptr);
        txArmed = can1Ctx.tx_mutex != nullptr;
    }
    return txArmed;
}

/** @brief 只记录 CAN1 锁定邮箱上的最终完成或失败位，不切任务。 */
void tx_complete_callback(CAN_HandleTypeDef* hcan, uint8_t mailbox_idx)
{
    CAN_context* ctx = get_can_ctx(hcan);
    const uint8_t bit = static_cast<uint8_t>(1U << mailbox_idx);
    // 老 HAL 在清 RQCP 之前调用此函数，所以硬件 RQCP 是锁存位且回调比清位先到。
    // 只认 tx_pending 持有的 RQCP+最终结果，不给别的总线、未完成的事务发通行证。
    if (!txArmed || hcan != &hcan1 || mailbox_idx > 2 || !(ctx->tx_pending & bit))
        return;
    // 不通过回调完成判定：HAL 在回调返回后才清 RQCP；任务轮询直接读真实硬件结果。
    ctx->tx_done |= bit;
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
    (void)hcan;
    (void)mailbox_idx;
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
    ctx->RxFifo0MsgPendingCallbackCnt++;

    CAN_RxHeaderTypeDef rxHdr;
    uint8_t rxBuf[8];
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHdr, rxBuf) != HAL_OK)
        {
            ctx->unexpected_errors++;
            break;
        }
        ctx->received_msg_cnt++;
        OnCanMessage(ctx, &rxHdr, rxBuf);
    }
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
    ctx->ErrorCallbackCnt++;

    uint32_t err = hcan->ErrorCode;
    if (err & HAL_CAN_ERROR_BOF)
        ctx->bus_off_cnt++;
    if (err & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
        ctx->rx_overrun_cnt++;
    if (err & ~(HAL_CAN_ERROR_BOF | HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
        ctx->unexpected_errors++;

    hcan->ErrorCode = HAL_CAN_ERROR_NONE;
}

/**
 * @brief 通过CAN总线发送消息
 *
 * 一个 CAN 发送任务独占提交结果，互斥锁让协议调用者逐帧等待。
 * 只有 tx_pending 标出的邮箱可被消费；超时后先收尾旧帧，绝不 abort 未知帧。
 * 返回 TXOK 不表示驱动器执行业务配置，业务回包才可证明已接收。
 * shortcut: 持续 Bus-Off/无 ACK 时当前帧可超时，后续帧会等待，不能当成功。
 *
 * @param canCtx CAN上下文
 * @param txData 发送数据缓冲区
 * @param txHeader CAN发送帧头
 */
CanTxResult CanSendMessage(CAN_context* canCtx, const uint8_t* txData,
                          const CAN_TxHeaderTypeDef* txHeader)
{
    CAN_context* ctx = &can1Ctx;
    // 只采用协议调用任务的同步结果；CAN ISR 不可调用此等待 API。
    if (canCtx != ctx || !canCtx->handle || !txData || !txHeader || !txArmed || !txTask ||
        txHeader->DLC != 8 || osKernelGetState() != osKernelRunning || txTask == osThreadGetId())
    {
        if (canCtx == ctx)
            ctx->unexpected_errors++;
        return CAN_TX_ERROR;
    }
    if (osMutexAcquire(ctx->tx_mutex, CAN_TX_QUEUE_TIMEOUT_MS) != osOK)
    {
        ctx->tx_timeout_cnt++;
        return CAN_TX_TX_TIMEOUT;
    }
    CAN_context& bus = *ctx;
    if (bus.handle->Instance != CAN1 || bus.handle->State != HAL_CAN_STATE_LISTENING)
    {
        bus.tx_timeout_cnt++;
        osMutexRelease(bus.tx_mutex);
        return CAN_TX_TX_TIMEOUT;
    }
    txRequest.header = *txHeader;
    memcpy(txRequest.data, txData, sizeof(txRequest.data));
    bus.tx_result = CAN_TX_TX_TIMEOUT;  // 发送任务未取走时也不含糊确定结果。
    // 运动/查询共用一个发送任务；配置可指定低优先级命令（急停优先关断）。
    const bool priority = txHeader->StdId == 0x7F0;  // 广播全失能：允许越过当前帧的阻塞排队
    const uint32_t request = CAN_TX_REQUEST | (priority ? CAN_TX_PRIORITY : 0U);
    osThreadFlagsSet(txTask, request);
    uint32_t ready = osThreadFlagsWait(CAN_TX_DONE, osFlagsWaitAny, osWaitForever);
    if (ready != CAN_TX_DONE)
        bus.unexpected_errors++;
    const CanTxResult result = bus.tx_result;
    osMutexRelease(bus.tx_mutex);
    return result;
}

static CanTxResult tx_poll_result(CAN_context* ctx, uint8_t slot)
{
    const uint32_t reqBit = CAN_TSR_RQCP0 << (slot * 8U);
    const uint32_t okBit = CAN_TSR_TXOK0 << (slot * 8U);
    const uint32_t tmeBit = CAN_TSR_TME0 << slot;
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const uint32_t flags = ctx->handle->Instance->TSR;
    CanTxResult result = CAN_TX_ACK_TIMEOUT;
    if (ctx->tx_pending)
    {
        if (flags & reqBit)
        {
            ctx->tx_pending = 0;
            const bool txok = (flags & okBit) && (flags & tmeBit);
            ctx->handle->Instance->TSR = reqBit;  // 本任务已验证持有该邮箱位。
            const uint32_t errBit = (CAN_TSR_TERR0 | CAN_TSR_ALST0) << (slot * 8U);
            if (flags & errBit)
                ctx->TxMailboxAbortCallbackCnt++;
            if (txok)
                ctx->TxMailboxCompleteCallbackCnt++;
            else
                ctx->unexpected_errors++;
            ctx->tx_result = txok ? CAN_TX_QUEUED : CAN_TX_ERROR;
        }
    }
    result = ctx->tx_result;
    __set_PRIMASK(saved);
    return result;
}

void CanServiceTransmit(void* argument)
{
    (void)argument;
    txTask = osThreadGetId();
    CAN_context* ctx = &can1Ctx;
    static constexpr uint32_t kMailboxBits[3] = {CAN_TX_MAILBOX0, CAN_TX_MAILBOX1, CAN_TX_MAILBOX2};
    for (;;)
    {
        uint32_t event = osThreadFlagsWait(CAN_TX_REQUEST, osFlagsWaitAny, osWaitForever);
        if (event != CAN_TX_REQUEST)
            continue;  // osThreadFlagsWait 已清 REQUEST，同时保留其它通知位。
        // 串行持锁调用；本次 REQUEST 已消费。错误可从硬件 RQCP/FSR 复查，未见成功不发 DONE。
        if (!ctx->handle || ctx->handle->Instance != CAN1 || ctx->handle->State != HAL_CAN_STATE_LISTENING)
        {
            ctx->tx_result = CAN_TX_ERROR;
            osThreadFlagsSet(txTask, CAN_TX_DONE);
            continue;
        }
        if (ctx->tx_pending)
        {
            if (tx_poll_result(ctx, ctx->tx_slot) == CAN_TX_QUEUED)
                ctx->tx_late_ok_cnt++;
            ctx->tx_result = CAN_TX_ERROR;
        }
        uint32_t mailbox = 0;
        ctx->tx_done = 0;
        if (!ctx->tx_pending && HAL_CAN_GetTxMailboxesFreeLevel(ctx->handle) > 0 &&
            HAL_CAN_AddTxMessage(ctx->handle, &txRequest.header, txRequest.data, &mailbox) == HAL_OK)
        {
            const unsigned slot = mailbox == kMailboxBits[0] ? 0 : mailbox == kMailboxBits[1] ? 1 : 2;
            ctx->tx_slot = slot;
            ctx->tx_pending = static_cast<uint8_t>(1U << slot);
            ctx->tx_msg_cnt++;
        }
        const uint32_t started = HAL_GetTick();
        while (ctx->tx_pending && (int32_t)(HAL_GetTick() - started) < CAN_TX_ACK_TIMEOUT_MS)
        {
            if (tx_poll_result(ctx, ctx->tx_slot) == CAN_TX_QUEUED)
                break;
            if (!ctx->tx_pending)
                break;
            if (ctx->tx_pending) osDelay(1);
        }
        if (ctx->tx_pending)
        {
            ctx->tx_ack_timeout_cnt++;
            ctx->tx_result = CAN_TX_TX_TIMEOUT;
        }
        if (ctx->tx_result == CAN_TX_ERROR)
            ctx->tx_timeout_cnt++;
        ctx->tx_done = 0;
        osThreadFlagsSet(txTask, CAN_TX_DONE);
        while (ctx->tx_pending)
        {
            const CanTxResult late = tx_poll_result(ctx, ctx->tx_slot);
            if (!ctx->tx_pending)
            {
                if (late == CAN_TX_QUEUED)
                    ctx->tx_late_ok_cnt++;
                break;
            }
            if (ctx->tx_pending) osDelay(1);
        }
    }
}
