/**
 * @file interface_uart.hpp
 * @brief UART通信接口 - 通过UART1/UART4/UART5进行数据收发
 *
 * 支持三路UART：
 *   - UART1：ASCII协议通信（调试串口）
 *   - UART4：ASCII协议通信 + 原生二进制协议
 *   - UART5：ASCII协议通信 + 原生二进制协议
 *
 * 使用DMA进行接收，通过环形缓冲区实现无阻塞的数据接收。
 */

#ifndef __INTERFACE_UART_HPP
#define __INTERFACE_UART_HPP

#ifdef __cplusplus

#include "fibre/protocol.hpp"

/** @brief UART1流输出指针，供printf功能使用 */
extern StreamSink *uart1StreamOutputPtr;

/** @brief UART4流输出指针，供printf功能使用 */
extern StreamSink *uart4StreamOutputPtr;

/** @brief UART5流输出指针，供printf功能使用 */
extern StreamSink *uart5StreamOutputPtr;

extern "C" {
#endif

#include <cmsis_os.h>

/** @brief UART服务任务句柄 */
extern osThreadId uart_thread;

/**
 * @brief 启动UART通信服务
 *
 * 配置DMA接收，创建UART通信线程。
 */
void StartUartServer(void);

#ifdef __cplusplus
}
#endif

#endif // __INTERFACE_UART_HPP
