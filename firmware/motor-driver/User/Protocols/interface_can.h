/**
 * @file interface_can.h
 * @brief CAN 通信协议接口头文件
 */

#ifndef STEPPER_MOTOR_DRIVER_INTERFACE_CAN_H
#define STEPPER_MOTOR_DRIVER_INTERFACE_CAN_H

#ifdef __cplusplus
extern "C" {
#endif
/*---------------------------- C Scope ---------------------------*/
#include "can.h"

void OnReceivedCANCommand(uint8_t _cmd, const uint8_t* _data, uint32_t _len);

#ifdef __cplusplus
}
#endif

#endif //STEPPER_MOTOR_DRIVER_INTERFACE_CAN_H
