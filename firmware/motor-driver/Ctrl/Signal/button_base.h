#ifndef STEPPER_MOTOR_DRIVER_BUTTON_BASE_H
#define STEPPER_MOTOR_DRIVER_BUTTON_BASE_H
#include <cstdint>

typedef enum
{
    UP,
    DOWN,
    LONG_PRESS,
    CLICK
} ButtonEvent;

class ButtonBase
{
public:


    explicit ButtonBase(uint8_t _id) :
            id(_id)
    {}

    ButtonBase(uint8_t _id, uint32_t _longPressTime) :
            id(_id), longPressTime(_longPressTime)
    {}

    void Tick(uint32_t _timeElapseMillis);
    void SetOnEventListener(void (* _callback)(ButtonEvent));

protected:
    uint8_t id;
    bool lastPinIO{};
    uint32_t timer=0;
    uint32_t pressTime{};
    uint32_t longPressTime = 2000;

    void (* OnEventFunc)(ButtonEvent){};

    virtual bool ReadButtonPinIO(uint8_t _id) = 0;
};
#endif //STEPPER_MOTOR_DRIVER_BUTTON_BASE_H
