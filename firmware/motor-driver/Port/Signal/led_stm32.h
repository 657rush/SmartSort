#ifndef STEPPER_MOTOR_DRIVER_LED_STM32_H
#define STEPPER_MOTOR_DRIVER_LED_STM32_H
#include "led_base.h"

class Led :public LedBase
{

public:
    void SetLedState(uint8_t _id, bool _state) override;

};
#endif //STEPPER_MOTOR_DRIVER_LED_STM32_H
