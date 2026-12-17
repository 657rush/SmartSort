/**
 * @file ascii_processor.cpp
 * @brief ASCII协议处理器实现 - 解析ASCII文本命令流
 *
 * ASCII协议是一种更简单、人类可读的协议，作为主二进制协议的替代方案。
 * 未来此协议可能会扩展以支持选定的GCode命令。
 * 支持的命令列表请参见 doc/ascii-protocol.md
 */

/* Includes ------------------------------------------------------------------*/

//#include "common_inc.h"
#include "ascii_processor.hpp"

/* Private macros ------------------------------------------------------------*/
/* Private typedef -----------------------------------------------------------*/
/* Global constant data ------------------------------------------------------*/
/* Global variables ----------------------------------------------------------*/
/* Private constant data -----------------------------------------------------*/

/** @brief 单行命令的最大长度 */
#define MAX_LINE_LENGTH 256

/** @brief 辅助宏：将符号转换为字符串 */
#define TO_STR_INNER(s) #s
#define TO_STR(s) TO_STR_INNER(s)

/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Function implementations --------------------------------------------------*/


/**
 * @brief 执行一条ASCII协议命令
 *
 * 将接收到的字节缓冲区复制到本地缓冲区，添加null终止符，
 * 然后根据通道类型分发到对应的命令处理函数。
 *
 * @param buffer 包含ASCII编码字符的缓冲区
 * @param len 缓冲区长度
 * @param response_channel 用于发送响应的流通道
 */
void ASCII_protocol_process_line(const uint8_t* buffer, size_t len, StreamSink &response_channel)
{
    static_assert(sizeof(char) == sizeof(uint8_t));

    // 将数据复制到本地缓冲区，以便插入null终止符
    char cmd[MAX_LINE_LENGTH + 1];
    if (len > MAX_LINE_LENGTH) len = MAX_LINE_LENGTH;
    memcpy(cmd, buffer, len);

    cmd[len] = 0; // 添加null终止符

    printf("[ASCII] Process line: '%s' len=%lu channel=%d\r\n", cmd, (unsigned long)len, response_channel.channelType);

    // 根据通道类型分发到对应的命令处理函数
    if (response_channel.channelType == StreamSink::CHANNEL_TYPE_USB)
        OnUsbAsciiCmd(cmd, len, response_channel);
    else if (response_channel.channelType == StreamSink::CHANNEL_TYPE_UART1)
        OnUart1AsciiCmd(cmd, len, response_channel);
    else if (response_channel.channelType == StreamSink::CHANNEL_TYPE_UART4)
        OnUart4AsciiCmd(cmd, len, response_channel);
    else if (response_channel.channelType == StreamSink::CHANNEL_TYPE_UART5)
        OnUart5AsciiCmd(cmd, len, response_channel);
}

/**
 * @brief 解析ASCII协议数据流
 *
 * 从字节流中逐字符提取命令行，以换行符（\r或\n）作为行结束标志。
 * 当检测到完整的一行时，调用ASCII_protocol_process_line进行处理。
 * 如果行过长（超过MAX_LINE_LENGTH），则丢弃该行并等待下一行。
 *
 * @param buffer 接收到的原始字节缓冲区
 * @param len 缓冲区长度
 * @param response_channel 用于发送响应的流通道
 */
void ASCII_protocol_parse_stream(const uint8_t* buffer, size_t len, StreamSink &response_channel)
{
    static uint8_t parse_buffer[MAX_LINE_LENGTH];
    static bool read_active = true;
    static uint32_t parse_buffer_idx = 0;

    while (len--)
    {
        // 如果行过长，重置缓冲区并等待下一行
        if (parse_buffer_idx >= MAX_LINE_LENGTH)
        {
            read_active = false;
            parse_buffer_idx = 0;
        }

        // 获取下一个字符
        uint8_t c = *(buffer++);
        bool is_end_of_line = (c == '\r' || c == '\n');
        if (is_end_of_line)
        {
            if (read_active)
                ASCII_protocol_process_line(parse_buffer, parse_buffer_idx, response_channel);
            parse_buffer_idx = 0;
            read_active = true;
        } else
        {
            if (read_active)
            {
                parse_buffer[parse_buffer_idx++] = c;
            }
        }
    }
}
