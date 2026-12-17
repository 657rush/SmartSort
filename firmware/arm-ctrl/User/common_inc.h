#ifndef ROBOT_ARM_CTRL_COMMON_INC_H
#define ROBOT_ARM_CTRL_COMMON_INC_H

/*---------------------------- C Scope ---------------------------*/
#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void Main(void);

#ifdef __cplusplus
}

/*---------------------------- C++ Scope ---------------------------*/
#include "analog.hpp"
#include "buzzer.hpp"
#include "communication.hpp"
#include "encoder.hpp"
#include "interface_can.hpp"
#include "interface_uart.hpp"
#include "interface_usb.hpp"
#include "MPU6050.hpp"
#include "pwm.hpp"
#include "rgb.hpp"
#include "U8g2lib.hpp"
#endif
#endif //ROBOT_ARM_CTRL_COMMON_INC_H
