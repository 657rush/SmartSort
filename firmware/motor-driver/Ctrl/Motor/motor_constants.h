/**
  ******************************************************************************
  * @file    motor_constants.h
  * @brief   电机常量定义头文件
  * @details 定义电机控制相关的常量和配置参数
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_MOTOR_CONSTANTS_H
#define STEPPER_MOTOR_DRIVER_MOTOR_CONSTANTS_H

#include <cstdint>

/**
  * @brief 控制频率（Hz）
  * @details 电机控制循环的执行频率，20kHz = 20000Hz
  *          即每50微秒执行一次控制
  */
extern const int32_t CONTROL_FREQUENCY;            // Hz

/**
  * @brief 控制周期（微秒）
  * @details 控制循环的周期时间，等于 1000000 / CONTROL_FREQUENCY
  */
extern const int32_t CONTROL_PERIOD;                    // uS

/**
  * @brief 电机一圈的硬件步数
  * @details 对于1.8°步距角的步进电机，一圈 = 360° / 1.8° = 200步
  */
extern const int32_t MOTOR_ONE_CIRCLE_HARD_STEPS; // for 1.8° step-motors

/**
  * @brief 软件细分步数
  * @details 电机一圈的电子细分步数，配合FOC细分控制
  */
extern const int32_t SOFT_DIVIDE_NUM;

/**
  * @brief 电机一圈的细分总步数
  * @details MOTOR_ONE_CIRCLE_HARD_STEPS * SOFT_DIVIDE_NUM
  *          例如：200 * 256 = 51200 步/圈
  */
extern const int32_t MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;

/**
  * @brief 校准分辨率
  * @details 电机校准时使用的分辨率精度
  *          2^14 = 16384，每状态使用uint16_t存储
  *          总共需要32K Flash存储校准数据
  */
extern const int32_t RESOLUTION;

#endif //STEPPER_MOTOR_DRIVER_MOTOR_CONSTANTS_H