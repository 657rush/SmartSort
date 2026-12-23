#ifndef STEPPER_MOTOR_DRIVER_INTERFACE_UART_H
#define STEPPER_MOTOR_DRIVER_INTERFACE_UART_H
#ifdef __cplusplus
extern "C" {
#endif
/*---------------------------- C Scope ---------------------------*/
#include "main.h"
#include <string.h>

    // 指令的最小长度
#define COMMAND_MIN_LENGTH 2

/**
 * @brief UART 环形缓冲区写入函数
 * @param data 要写入的数据指针
 * @param length 数据长度
 * @return 写入成功返回1，失败返回0
 */
uint8_t UartWriteData(uint8_t *data, uint8_t length);

/**
 * @brief UART 命令接收处理函数
 * @return 成功解析命令返回1，无命令返回0
 * @note 在主循环中调用，从环形缓冲区读取并解析命令
 */
uint8_t UartReceiveCommand();

#ifdef __cplusplus
}

/*---------------------------- C++ Scope ---------------------------*/
#include <cstdio>
#endif
#endif //STEPPER_MOTOR_DRIVER_INTERFACE_UART_H
