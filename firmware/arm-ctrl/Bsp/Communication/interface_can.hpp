/**
 * @file interface_can.hpp
 * @brief CAN总线通信接口 - CAN节点配置、心跳消息、节点ID协商
 *
 * 支持CAN1和CAN2两路CAN总线。
 * 实现零配置节点ID协商机制，通过心跳消息自动分配节点ID。
 */

#ifndef __INTERFACE_CAN_HPP
#define __INTERFACE_CAN_HPP

#include "fibre/protocol.hpp"
#include <stm32f4xx_hal.h>
#include <cmsis_os.h>
#include "freertos_inc.h"

enum CanTxResult : uint8_t {
    CAN_TX_QUEUED = 0,  // STM32 发送已完成（TXOK）；不代表驱动器执行或回包 ACK
    CAN_TX_TX_TIMEOUT = 1,
    CAN_TX_ACK_TIMEOUT = 2,
    CAN_TX_ERROR = 3,
    CAN_TX_ACKED = 4,   // 仅发送任务内部状态，返回前转为 CAN_TX_QUEUED
    CAN_TX_TIMEOUT = 5,
};


/**
 * @brief CAN通信上下文结构体
 *
 * 保存一个CAN总线实例的所有状态信息，包括节点ID、心跳、统计等。
 */
struct CAN_context
{
    CAN_HandleTypeDef* handle = nullptr;    /**< CAN HAL句柄 */
    uint8_t node_id = 0;                    /**< 当前节点ID */
    uint64_t serial_number = 0;             /**< 设备唯一序列号 */

    uint32_t node_ids_in_use_0[4];  /**< 128位位图：记录1秒内使用的节点ID */
    uint32_t node_ids_in_use_1[4];  /**< 128位位图：记录1-2秒前使用的节点ID */

    uint32_t last_heartbeat_mailbox = 0;    /**< 上次心跳发送使用的邮箱编号 */
    uint32_t tx_msg_cnt = 0;                /**< 成功提交邮箱的计数，不等于总线送达 */

    uint8_t node_id_rng_state = 0;          /**< 节点ID随机数生成状态 */

    osSemaphoreId_t sem_send_heartbeat;     /**< 心跳发送信号量 */
    osMutexId_t tx_mutex = nullptr;         /**< CAN发送互斥锁 */

    // 各类回调计数（用于调试和统计）
    uint32_t TxMailboxCompleteCallbackCnt = 0;   /**< 发送邮箱 TXOK 回调计数 */
    uint32_t TxMailboxAbortCallbackCnt = 0;      /**< 发送邮箱中止回调计数 */
    int RxFifo0MsgPendingCallbackCnt = 0;        /**< RX FIFO0消息待处理回调计数 */
    int RxFifo0FullCallbackCnt = 0;              /**< RX FIFO0满回调计数 */
    int RxFifo1MsgPendingCallbackCnt = 0;        /**< RX FIFO1消息待处理回调计数 */
    int RxFifo1FullCallbackCnt = 0;              /**< RX FIFO1满回调计数 */
    int SleepCallbackCnt = 0;                    /**< 睡眠回调计数 */
    int WakeUpFromRxMsgCallbackCnt = 0;          /**< 接收消息唤醒回调计数 */
    int ErrorCallbackCnt = 0;                    /**< 错误回调计数 */

    uint32_t received_msg_cnt = 0;          /**< 接收消息计数 */
    uint32_t received_ack = 0;              /**< 接收ACK计数 */
    uint32_t unexpected_errors = 0;         /**< 意外错误计数 */
    uint32_t unhandled_messages = 0;        /**< 未处理消息计数 */
    uint32_t bus_off_cnt = 0;               /**< Bus-Off错误计数 */
    uint32_t tx_timeout_cnt = 0;            /**< 发送超时计数 */
    uint32_t rx_overrun_cnt = 0;            /**< RX FIFO溢出计数 */
    uint32_t tx_ack_timeout_cnt = 0;        /**< 已发出但未在时限内确认送达 */
    uint32_t tx_late_ok_cnt = 0;            /**< 超时后才出现 TXOK 的旧帧 */
    volatile uint8_t tx_pending = 0;         /**< 发送任务等待当前帧结果的掩码 */
    volatile uint8_t tx_done = 0;            /**< 已登记回包的邮箱来信号 */
    uint8_t tx_slot = 0;                      /**< 当前持有的邮箱编号 */
    CanTxResult tx_result = CAN_TX_ERROR;
};

/**
 * @brief 根据CAN HAL句柄获取对应的CAN上下文
 * @param hcan CAN HAL句柄
 * @return 对应的CAN_context指针，如果未找到则返回nullptr
 */
struct CAN_context* get_can_ctx(CAN_HandleTypeDef* hcan);

/**
 * @brief 启动CAN通信服务
 *
 * 配置CAN过滤器、启动CAN外设、激活中断通知。
 *
 * @param hcan CAN外设基地址
 * @return true表示成功，false表示失败
 */
bool StartCanServer(CAN_TypeDef* hcan);
extern "C" bool CanStartTransmit(void);

/**
 * @brief 通过CAN总线发送消息
 * @note 串行逐帧提交并等待 TXOK（帧级应答，不是驱动板已执行的业务回包）。
 * @param canCtx CAN上下文
 * @param txData 发送数据缓冲区
 * @param txHeader CAN发送帧头
 * @return CAN_TX_QUEUED 表示 STM32 发送完成（TXOK），其余是未确认/失败
 */
CanTxResult CanSendMessage(CAN_context* canCtx, const uint8_t* txData,
                          const CAN_TxHeaderTypeDef* txHeader);

/**
 * @brief CAN消息接收回调处理
 *
 * 处理接收到的CAN消息，包括心跳消息和常规消息。
 *
 * @param canCtx CAN上下文
 * @param rxHeader 接收帧头
 * @param data 接收数据缓冲区
 */
void OnCanMessage(CAN_context* canCtx, CAN_RxHeaderTypeDef* rxHeader, uint8_t* data);

#endif // __INTERFACE_CAN_HPP
