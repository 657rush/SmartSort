/**
 * @file interface_usb.hpp
 * @brief USB通信接口 - 通过USB CDC（虚拟串口）进行数据收发
 *
 * 支持两个USB端点：
 *   - CDC端点：用于ASCII协议通信（虚拟串口）
 *   - ODrive端点：用于原生二进制协议通信
 */

#ifndef __INTERFACE_USB_HPP
#define __INTERFACE_USB_HPP

#ifdef __cplusplus

#include "fibre/protocol.hpp"

/** @brief USB流输出指针，供printf功能使用 */
extern StreamSink *usbStreamOutputPtr;

extern "C" {
#endif

#include <cmsis_os.h>
#include <stdint.h>
#include "usb_device.h"

/**
 * @brief USB通信统计信息结构体
 */
typedef struct
{
    uint32_t rx_cnt;          /**< 接收数据包计数 */
    uint32_t tx_cnt;          /**< 发送数据包计数 */
    uint32_t tx_overrun_cnt;  /**< 发送溢出计数 */
} USBStats_t;

extern USBStats_t usb_stats_;

/**
 * @brief USB接收数据包处理函数
 *
 * 由CDC_Receive_FS回调函数调用，将接收到的数据交给通信线程处理。
 *
 * @param buf 接收数据缓冲区
 * @param len 数据长度
 * @param endpoint_pair 端点对编号
 */
void usb_rx_process_packet(uint8_t *buf, uint32_t len, uint8_t endpoint_pair);

/**
 * @brief 启动USB通信服务
 *
 * 创建USB通信线程，负责处理USB接收和发送数据。
 */
void StartUsbServer(void);

#ifdef __cplusplus
}
#endif

#endif // __INTERFACE_USB_HPP
