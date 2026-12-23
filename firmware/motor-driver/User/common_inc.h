#ifndef STEPPER_MOTOR_DRIVER_COMMON_INC_H
#define STEPPER_MOTOR_DRIVER_COMMON_INC_H

#ifdef __cplusplus
extern "C" {
#endif
/*---------------------------- C Scope ---------------------------*/
#include "stdint-gcc.h"
#include "retarget.h"

    void Main();

#ifdef __cplusplus
}
/*---------------------------- C++ Scope ---------------------------*/
#include <cstdio>
#include "eeprom_interface.h"
#include "motor.h"
#include "motor_constants.h"
#include "mt6816_stm32.h"
#include "tb67h450_stm32.h"
#include "encoder_calibrator_stm32.h"
#include "button_stm32.h"
#include "led_stm32.h"
#include "interface_can.h"
#include "interface_uart.h"
#endif
#endif //STEPPER_MOTOR_DRIVER_COMMON_INC_H
