#ifndef STEPPER_MOTOR_DRIVER_ENCODER_CALIBRATOR_STM32_H
#define STEPPER_MOTOR_DRIVER_ENCODER_CALIBRATOR_STM32_H
#include "encoder_calibrator_base.h"

class EncoderCalibrator : public EncoderCalibratorBase
{
public:
    explicit EncoderCalibrator(Motor* _motor) : EncoderCalibratorBase(_motor)
    {}


private:
    void BeginWriteFlash() override;
    void EndWriteFlash() override;
    void ClearFlash() override;
    void WriteFlash16bitsAppend(uint16_t _data) override;
};
#endif //STEPPER_MOTOR_DRIVER_ENCODER_CALIBRATOR_STM32_H
