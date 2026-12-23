#ifndef STEPPER_MOTOR_DRIVER_LED_BASE_H
#define STEPPER_MOTOR_DRIVER_LED_BASE_H

#include <cstdint>
#include "motor.h"

class LedBase
{
public:
    LedBase()
    = default;

    void Tick(uint32_t _timeElapseMillis, State_t _state);
    void Status(uint8_t id, bool on);
    virtual void SetLedState(uint8_t _id, bool _state) = 0;

private:
    uint32_t timer = 0;
    uint32_t timerHeartBeat = 0;
    bool motorEnable = false;
    bool heartBeatEnable = false;
    uint8_t heartBeatPhase = 1;
    uint8_t blinkNum = 0;
    uint8_t targetBlinkNum = 0;
    uint32_t timerBlink = 0;
    uint8_t blinkPhase = 1;
};
#endif //STEPPER_MOTOR_DRIVER_LED_BASE_H
