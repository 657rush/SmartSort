/**
 * @file ascii_processor.hpp
 * @brief ASCII协议处理器 - 解析和处理通过UART/USB接收的ASCII文本命令
 *
 * ASCII协议是一种人类可读的简单文本协议，作为主二进制协议的替代方案。
 * 支持的命令列表请参见 doc/ascii-protocol.md
 */

#ifndef ROBOT_ARM_CTRL_ASCII_PROCESSOR_HPP
#define ROBOT_ARM_CTRL_ASCII_PROCESSOR_HPP

/* Includes ------------------------------------------------------------------*/
#include <fibre/protocol.hpp>

#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
/* Exported functions --------------------------------------------------------*/

/**
 * @brief 解析ASCII协议数据流，从字节流中提取完整的命令行
 * @param buffer 接收到的原始字节缓冲区
 * @param len 缓冲区长度
 * @param response_channel 用于发送响应的流通道
 */
void ASCII_protocol_parse_stream(const uint8_t* buffer, size_t len, StreamSink& response_channel);

/**
 * @brief 处理来自USB虚拟串口的ASCII命令
 * @param _cmd 以null结尾的命令字符串
 * @param _len 命令长度
 * @param _responseChannel 响应通道
 */
void OnUsbAsciiCmd(const char* _cmd, size_t _len, StreamSink& _responseChannel);

/**
 * @brief 处理来自UART1的ASCII命令
 * @param _cmd 以null结尾的命令字符串
 * @param _len 命令长度
 * @param _responseChannel 响应通道
 */
void OnUart1AsciiCmd(const char* _cmd, size_t _len, StreamSink& _responseChannel);

/**
 * @brief 处理来自UART4的ASCII命令
 * @param _cmd 以null结尾的命令字符串
 * @param _len 命令长度
 * @param _responseChannel 响应通道
 */
void OnUart4AsciiCmd(const char* _cmd, size_t _len, StreamSink& _responseChannel);

/**
 * @brief 处理来自UART5的ASCII命令
 * @param _cmd 以null结尾的命令字符串
 * @param _len 命令长度
 * @param _responseChannel 响应通道
 */
void OnUart5AsciiCmd(const char* _cmd, size_t _len, StreamSink& _responseChannel);

/**
 * @brief 通过指定通道发送响应消息
 *
 * 使用此函数代替printf，因为printf会向所有通道发送消息。
 * 本函数只向指定的单一通道（UART或USB-VCP）发送响应。
 *
 * @tparam TArgs 可变模板参数类型
 * @param output 目标输出流通道
 * @param fmt printf风格的格式化字符串
 * @param args 格式化参数
 */
template<typename ... TArgs>
void Respond(StreamSink &output , const char *fmt, TArgs &&... args)
{
    char response[256];
    int n = snprintf(response, sizeof(response), fmt, std::forward<TArgs>(args)...);
    if (n <= 0) return;
    size_t len = (static_cast<size_t>(n) >= sizeof(response))
                     ? (sizeof(response) - 1)
                     : static_cast<size_t>(n);
    output.process_bytes((uint8_t *) response, len, nullptr);
}


#endif //ROBOT_ARM_CTRL_ASCII_PROCESSOR_HPP
