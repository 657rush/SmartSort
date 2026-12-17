/**
 * @file interface_uart.cpp
 * @brief UART通信接口实现 - UART1/UART4/UART5 DMA收发、ASCII协议解析
 *
 * 数据流架构：
 *   UART接收 -> DMA环形缓冲区 -> UartServerTask线程 -> 二进制协议解析 + ASCII协议解析
 *   发送数据 -> UART1Sender/UART4Sender/UART5Sender::process_bytes() -> HAL_UART_Transmit_DMA()
 *
 * 接收使用DMA开环连续环形缓冲区模式，通过1ms周期轮询DMA指针来跟踪新数据。
 */

//#include "common_inc.h"
#include "interface_uart.hpp"
#include "ascii_processor.hpp"
#include "fibre/protocol.hpp"
#include "usart.h"
#include "freertos_inc.h"

/** @brief UART发送缓冲区大小 */
#define UART_TX_BUFFER_SIZE 64

/** @brief UART接收缓冲区大小（DMA环形缓冲区）
 *  原来是 64，但通信任务每 1ms 才轮询一次 DMA 指针（osDelay(1)）。
 *  #STATUS 的回复本身就有 64+ 字节，加上 TRACE 的连续输出，
 *  64 字节的环形缓冲会在一次轮询周期内被写满覆盖，造成日志乱码/截断。
 *  改到 512 留足一个轮询周期的余量。
 */
#define UART_RX_BUFFER_SIZE 512

// DMA开环连续环形缓冲区
// 通过1ms周期的延迟轮询来追踪DMA指针位置
// dma_rx_buffer[0] 对应 UART1, dma_rx_buffer[1] 对应 UART4, dma_rx_buffer[2] 对应 UART5
// 注意：与UART_IDX_XXX枚举值对应
static uint8_t dma_rx_buffer[3][UART_RX_BUFFER_SIZE];

/** @brief DMA上次接收索引，用于检测环形缓冲区中新到达的数据 */
static uint32_t dma_last_rcv_idx[3];

/** @brief UART索引枚举（与dma_rx_buffer数组索引对应） */
typedef enum {
    UART_IDX_1 = 0,  // UART1 (调试串口)
    UART_IDX_4 = 1,  // UART4
    UART_IDX_5 = 2   // UART5
} UART_Index_t;

// FIXME: stdlib不了解CMSIS线程，所以这里只能使用全局变量
// static thread_local uint32_t deadline_ms = 0;

/** @brief UART服务任务句柄 */
osThreadId_t uartServerTaskHandle;


/**
 * @brief UART1数据发送器
 *
 * 继承自StreamSink，实现通过UART1发送字节流的功能。
 * 使用DMA发送，每次发送最多UART_TX_BUFFER_SIZE字节。
 */
class UART1Sender : public StreamSink
{
public:
    UART1Sender()
    {
        channelType = CHANNEL_TYPE_UART1;
    }

    /**
     * @brief 发送字节流
     *
     * 循环发送直到所有字节发送完毕，每次发送一个UART_TX_BUFFER_SIZE大小的数据块。
     * 使用信号量同步，确保DMA传输完成后再发送下一块数据。
     *
     * @param buffer 数据缓冲区
     * @param length 数据长度
     * @param processed_bytes 输出参数：实际处理的字节数
     * @return 0表示成功，-1表示失败（超时或DMA错误）
     */
    int process_bytes(const uint8_t* buffer, size_t length, size_t* processed_bytes) override
    {
        while (length)
        {
            size_t chunk = length < UART_TX_BUFFER_SIZE ? length : UART_TX_BUFFER_SIZE;
            // 等待UART DMA就绪
            if (osSemaphoreAcquire(sem_uart1_dma, PROTOCOL_SERVER_TIMEOUT_MS) != osOK)
            {
                printf("[UART1-TX] semaphore timeout!\r\n");
                return -1;
            }
            // 发送数据块
            memcpy(tx_buf_, buffer, chunk);
            printf("[UART1-TX] Sending %lu bytes...\r\n", (unsigned long)chunk);
            if (HAL_UART_Transmit_DMA(&huart1, tx_buf_, chunk) != HAL_OK)
            {
                printf("[UART1-TX] DMA start failed! gState=%d, ErrorCode=%lu\r\n", huart1.gState, huart1.ErrorCode);
                osSemaphoreRelease(sem_uart1_dma);
                return -1;
            }
            buffer += chunk;
            length -= chunk;
            if (processed_bytes)
                *processed_bytes += chunk;
        }
        return 0;
    }

    size_t get_free_space() override
    { return SIZE_MAX; }

private:
    uint8_t tx_buf_[UART_TX_BUFFER_SIZE];   /**< 发送缓冲区 */
} uart1_stream_output;


/**
 * @brief UART4数据发送器
 *
 * 继承自StreamSink，实现通过UART4发送字节流的功能。
 * 使用DMA发送，每次发送最多UART_TX_BUFFER_SIZE字节。
 */
class UART4Sender : public StreamSink
{
public:
    UART4Sender()
    {
        channelType = CHANNEL_TYPE_UART4;
    }

    /**
     * @brief 发送字节流
     *
     * 循环发送直到所有字节发送完毕，每次发送一个UART_TX_BUFFER_SIZE大小的数据块。
     * 使用信号量同步，确保DMA传输完成后再发送下一块数据。
     *
     * @param buffer 数据缓冲区
     * @param length 数据长度
     * @param processed_bytes 输出参数：实际处理的字节数
     * @return 0表示成功，-1表示失败（超时或DMA错误）
     */
    int process_bytes(const uint8_t* buffer, size_t length, size_t* processed_bytes) override
    {
        while (length)
        {
            size_t chunk = length < UART_TX_BUFFER_SIZE ? length : UART_TX_BUFFER_SIZE;
            // 等待UART DMA就绪
            // TODO: 实现环形缓冲区以获得更连续的数据流
            if (osSemaphoreAcquire(sem_uart4_dma, PROTOCOL_SERVER_TIMEOUT_MS) != osOK)
                return -1;
            // 发送数据块
            memcpy(tx_buf_, buffer, chunk);
            if (HAL_UART_Transmit_DMA(&huart4, tx_buf_, chunk) != HAL_OK)
                return -1;
            buffer += chunk;
            length -= chunk;
            if (processed_bytes)
                *processed_bytes += chunk;
        }
        return 0;
    }

    size_t get_free_space() override
    { return SIZE_MAX; }

private:
    uint8_t tx_buf_[UART_TX_BUFFER_SIZE];   /**< 发送缓冲区 */
} uart4_stream_output;


/**
 * @brief UART5数据发送器
 *
 * 继承自StreamSink，实现通过UART5发送字节流的功能。
 * 与UART4Sender功能相同，但使用UART5的DMA和信号量。
 */
class UART5Sender : public StreamSink
{
public:
    UART5Sender()
    {
        channelType = CHANNEL_TYPE_UART5;
    }

    /**
     * @brief 发送字节流
     *
     * 循环发送直到所有字节发送完毕，每次发送一个UART_TX_BUFFER_SIZE大小的数据块。
     *
     * @param buffer 数据缓冲区
     * @param length 数据长度
     * @param processed_bytes 输出参数：实际处理的字节数
     * @return 0表示成功，-1表示失败（超时或DMA错误）
     */
    int process_bytes(const uint8_t* buffer, size_t length, size_t* processed_bytes) override
    {
        while (length)
        {
            size_t chunk = length < UART_TX_BUFFER_SIZE ? length : UART_TX_BUFFER_SIZE;
            // 等待UART DMA就绪
            // TODO: 实现环形缓冲区以获得更连续的数据流
            if (osSemaphoreAcquire(sem_uart5_dma, PROTOCOL_SERVER_TIMEOUT_MS) != osOK)
                return -1;
            // 发送数据块
            memcpy(tx_buf_, buffer, chunk);
            if (HAL_UART_Transmit_DMA(&huart5, tx_buf_, chunk) != HAL_OK)
                return -1;
            buffer += chunk;
            length -= chunk;
            if (processed_bytes)
                *processed_bytes += chunk;
        }
        return 0;
    }

    size_t get_free_space() override
    { return SIZE_MAX; }

private:
    uint8_t tx_buf_[UART_TX_BUFFER_SIZE];   /**< 发送缓冲区 */
} uart5_stream_output;


/** @brief UART1流输出指针（供printf等外部使用） */
StreamSink* uart1StreamOutputPtr = &uart1_stream_output;

/** @brief UART1数据包输出（将流输出包装为数据包输出） */
StreamBasedPacketSink uart1_packet_output(uart1_stream_output);

/** @brief UART1双向数据包通道 */
BidirectionalPacketBasedChannel uart1_channel(uart1_packet_output);

/** @brief UART1流到数据包分段器（接收方向） */
StreamToPacketSegmenter uart1_stream_input(uart1_channel);


/** @brief UART4流输出指针（供printf等外部使用） */
StreamSink* uart4StreamOutputPtr = &uart4_stream_output;

/** @brief UART4数据包输出（将流输出包装为数据包输出） */
StreamBasedPacketSink uart4_packet_output(uart4_stream_output);

/** @brief UART4双向数据包通道 */
BidirectionalPacketBasedChannel uart4_channel(uart4_packet_output);

/** @brief UART4流到数据包分段器（接收方向） */
StreamToPacketSegmenter uart4_stream_input(uart4_channel);


/** @brief UART5流输出指针（供printf等外部使用） */
StreamSink* uart5StreamOutputPtr = &uart5_stream_output;

/** @brief UART5数据包输出（将流输出包装为数据包输出） */
StreamBasedPacketSink uart5_packet_output(uart5_stream_output);

/** @brief UART5双向数据包通道 */
BidirectionalPacketBasedChannel uart5_channel(uart5_packet_output);

/** @brief UART5流到数据包分段器（接收方向） */
StreamToPacketSegmenter uart5_stream_input(uart5_channel);


/**
 * @brief UART服务任务主函数
 *
 * 无限循环执行以下操作：
 *   1. 检查UART1/UART4/UART5是否有错误，如有则重启DMA接收
 *   2. 通过读取DMA的NDTR寄存器计算环形缓冲区的新数据位置
 *   3. 将新数据分别送入二进制协议解析器和ASCII协议解析器
 *   4. 延迟1ms后继续下一轮轮询
 *
 * 环形缓冲区处理：由于DMA是循环模式，当写指针回绕时会分两段处理数据。
 *
 * @param ctx 线程上下文（未使用）
 */
static void UartServerTask(void* ctx)
{
    (void) ctx;

    for (;;)
    {
        // ====== UART1 处理 ======

        // 检查UART1错误，如有错误则中止当前接收并重新启动DMA接收
        if (huart1.ErrorCode != HAL_UART_ERROR_NONE)
        {
            printf("[UART1] Error: %lu, restarting DMA\r\n", huart1.ErrorCode);
            HAL_UART_AbortReceive(&huart1);
            HAL_UART_Receive_DMA(&huart1, dma_rx_buffer[UART_IDX_1], sizeof(dma_rx_buffer[UART_IDX_1]));
        }
        // 获取环形缓冲区"写指针"位置（DMA下一个要写入的位置）
        uint32_t new_rcv_idx = UART_RX_BUFFER_SIZE - huart1.hdmarx->Instance->NDTR;

        // 处理新到达的数据（可能分两段：回绕前和回绕后）
        if (new_rcv_idx < dma_last_rcv_idx[UART_IDX_1])
        {
            // DMA指针回绕：处理从上次位置到缓冲区末尾的数据
            printf("[UART1] Wrap: idx %lu->%lu, len %lu\r\n", dma_last_rcv_idx[UART_IDX_1], new_rcv_idx, UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_1]);
            uart1_stream_input.process_bytes(dma_rx_buffer[UART_IDX_1] + dma_last_rcv_idx[UART_IDX_1],
                                             UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_1],
                                             nullptr);
            ASCII_protocol_parse_stream(dma_rx_buffer[UART_IDX_1] + dma_last_rcv_idx[UART_IDX_1],
                                        UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_1], uart1_stream_output);
            dma_last_rcv_idx[UART_IDX_1] = 0;
        }
        if (new_rcv_idx > dma_last_rcv_idx[UART_IDX_1])
        {
            // 处理从上次位置到当前写指针位置的数据
            printf("[UART1] Data: idx %lu->%lu, len %lu\r\n", dma_last_rcv_idx[UART_IDX_1], new_rcv_idx, new_rcv_idx - dma_last_rcv_idx[UART_IDX_1]);
            uart1_stream_input.process_bytes(dma_rx_buffer[UART_IDX_1] + dma_last_rcv_idx[UART_IDX_1],
                                             new_rcv_idx - dma_last_rcv_idx[UART_IDX_1],
                                             nullptr);
            ASCII_protocol_parse_stream(dma_rx_buffer[UART_IDX_1] + dma_last_rcv_idx[UART_IDX_1],
                                        new_rcv_idx - dma_last_rcv_idx[UART_IDX_1], uart1_stream_output);
            dma_last_rcv_idx[UART_IDX_1] = new_rcv_idx;
        }


        // ====== UART4 处理 ======

        // 检查UART4错误，如有错误则中止当前接收并重新启动DMA接收
        if (huart4.ErrorCode != HAL_UART_ERROR_NONE)
        {
            HAL_UART_AbortReceive(&huart4);
            HAL_UART_Receive_DMA(&huart4, dma_rx_buffer[UART_IDX_4], sizeof(dma_rx_buffer[UART_IDX_4]));
        }
        // 获取环形缓冲区"写指针"位置（DMA下一个要写入的位置）
        new_rcv_idx = UART_RX_BUFFER_SIZE - huart4.hdmarx->Instance->NDTR;

        // 处理新到达的数据（可能分两段：回绕前和回绕后）
        if (new_rcv_idx < dma_last_rcv_idx[UART_IDX_4])
        {
            // DMA指针回绕：处理从上次位置到缓冲区末尾的数据
            uart4_stream_input.process_bytes(dma_rx_buffer[UART_IDX_4] + dma_last_rcv_idx[UART_IDX_4],
                                             UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_4],
                                             nullptr);
            ASCII_protocol_parse_stream(dma_rx_buffer[UART_IDX_4] + dma_last_rcv_idx[UART_IDX_4],
                                        UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_4], uart4_stream_output);
            dma_last_rcv_idx[UART_IDX_4] = 0;
        }
        if (new_rcv_idx > dma_last_rcv_idx[UART_IDX_4])
        {
            // 处理从上次位置到当前写指针位置的数据
            uart4_stream_input.process_bytes(dma_rx_buffer[UART_IDX_4] + dma_last_rcv_idx[UART_IDX_4],
                                             new_rcv_idx - dma_last_rcv_idx[UART_IDX_4],
                                             nullptr);
            ASCII_protocol_parse_stream(dma_rx_buffer[UART_IDX_4] + dma_last_rcv_idx[UART_IDX_4],
                                        new_rcv_idx - dma_last_rcv_idx[UART_IDX_4], uart4_stream_output);
            dma_last_rcv_idx[UART_IDX_4] = new_rcv_idx;
        }


        // ====== UART5 处理 ======

        // 检查UART5错误，如有错误则中止当前接收并重新启动DMA接收
        if (huart5.ErrorCode != HAL_UART_ERROR_NONE)
        {
            HAL_UART_AbortReceive(&huart5);
            HAL_UART_Receive_DMA(&huart5, dma_rx_buffer[UART_IDX_5], sizeof(dma_rx_buffer[UART_IDX_5]));
        }
        // 获取环形缓冲区"写指针"位置
        new_rcv_idx = UART_RX_BUFFER_SIZE - huart5.hdmarx->Instance->NDTR;

        // 处理新到达的数据（可能分两段：回绕前和回绕后）
        if (new_rcv_idx < dma_last_rcv_idx[UART_IDX_5])
        {
            // DMA指针回绕：处理从上次位置到缓冲区末尾的数据
            uart5_stream_input.process_bytes(dma_rx_buffer[UART_IDX_5] + dma_last_rcv_idx[UART_IDX_5],
                                             UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_5],
                                             nullptr);
            ASCII_protocol_parse_stream(dma_rx_buffer[UART_IDX_5] + dma_last_rcv_idx[UART_IDX_5],
                                        UART_RX_BUFFER_SIZE - dma_last_rcv_idx[UART_IDX_5], uart5_stream_output);
            dma_last_rcv_idx[UART_IDX_5] = 0;
        }
        if (new_rcv_idx > dma_last_rcv_idx[UART_IDX_5])
        {
            // 处理从上次位置到当前写指针位置的数据
            uart5_stream_input.process_bytes(dma_rx_buffer[UART_IDX_5] + dma_last_rcv_idx[UART_IDX_5],
                                             new_rcv_idx - dma_last_rcv_idx[UART_IDX_5],
                                             nullptr);
            ASCII_protocol_parse_stream(dma_rx_buffer[UART_IDX_5] + dma_last_rcv_idx[UART_IDX_5],
                                        new_rcv_idx - dma_last_rcv_idx[UART_IDX_5], uart5_stream_output);
            dma_last_rcv_idx[UART_IDX_5] = new_rcv_idx;
        }


        osDelay(1);
    };
}

/** @brief UART服务任务属性配置 */
const osThreadAttr_t uartServerTask_attributes = {
    .name = "UartServerTask",
    .stack_size = 2000,
    .priority = (osPriority_t) osPriorityNormal,
};

/**
 * @brief 启动UART通信服务
 *
 * 初始化DMA接收（环形缓冲区模式），创建UART通信线程。
 * 不使用中断来获取数据，而是通过周期性地从环形缓冲区读取数据
 * 到解析缓冲区，由状态机控制处理流程。
 */
void StartUartServer()
{
    // DMA配置为环形缓冲区模式，持续接收数据
    // 不使用中断获取数据，而是通过周期轮询的方式从环形缓冲区读取数据
    HAL_UART_Receive_DMA(&huart1, dma_rx_buffer[UART_IDX_1], sizeof(dma_rx_buffer[UART_IDX_1]));
    dma_last_rcv_idx[UART_IDX_1] = UART_RX_BUFFER_SIZE - huart1.hdmarx->Instance->NDTR;

    HAL_UART_Receive_DMA(&huart4, dma_rx_buffer[UART_IDX_4], sizeof(dma_rx_buffer[UART_IDX_4]));
    dma_last_rcv_idx[UART_IDX_4] = UART_RX_BUFFER_SIZE - huart4.hdmarx->Instance->NDTR;

    HAL_UART_Receive_DMA(&huart5, dma_rx_buffer[UART_IDX_5], sizeof(dma_rx_buffer[UART_IDX_5]));
    dma_last_rcv_idx[UART_IDX_5] = UART_RX_BUFFER_SIZE - huart5.hdmarx->Instance->NDTR;

    // 启动UART通信线程
    uartServerTaskHandle = osThreadNew(UartServerTask, nullptr, &uartServerTask_attributes);
}

/**
 * @brief UART发送完成回调
 *
 * 当DMA发送完成时，释放对应的信号量，允许发送下一块数据。
 *
 * @param huart UART句柄
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart->Instance == USART1)
        osSemaphoreRelease(sem_uart1_dma);
    else if (huart->Instance == UART4)
        osSemaphoreRelease(sem_uart4_dma);
    else if (huart->Instance == UART5)
        osSemaphoreRelease(sem_uart5_dma);
}
