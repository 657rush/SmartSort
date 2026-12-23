/**
  ******************************************************************************
  * @file    motor_constants.cpp
  * @brief   电机常量定义实现文件
  * @details 定义电机控制相关的常量值
  ******************************************************************************
  */

#include "motor_constants.h"

// ========== 运动规划常量 ==========

/**
  * @brief 控制频率：20000 Hz
  * @details 电机控制循环的执行频率
  *          周期：1000000 / 20000 = 50 微秒
  */
const int32_t CONTROL_FREQUENCY = 20000;                    // Hz

/**
  * @brief 控制周期：50 微秒
  * @details 控制循环的周期时间
  */
const int32_t CONTROL_PERIOD = 1000000 / CONTROL_FREQUENCY; // uS

// ========== 电机控制器常量 ==========

/**
  * @brief 电机一圈的硬件步数：200
  * @details 对于1.8°步距角的步进电机
  *          计算：360° / 1.8° = 200 步/圈
  */
const int32_t MOTOR_ONE_CIRCLE_HARD_STEPS = 200; // for 1.8° step-motors

/**
  * @brief 软件细分步数：256
  * @details FOC电子细分数
  *          将200个硬件步进一步细分为256个电子位置
  */
const int32_t SOFT_DIVIDE_NUM = 256;

/**
  * @brief 电机一圈的细分总步数：51200
  * @details MOTOR_ONE_CIRCLE_HARD_STEPS * SOFT_DIVIDE_NUM
  *          = 200 * 256 = 51200 步/圈
  *          这是电机一圈的完整电子细分步数
  */
const int32_t MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS = MOTOR_ONE_CIRCLE_HARD_STEPS * SOFT_DIVIDE_NUM;

/**
  * @brief 校准分辨率：16384
  * @details 分辨率 = 2^14 = 16384
  *
  * 校准说明：
  * - 每个校准状态使用一个 uint16_t (2字节) 存储
  * - 总共需要 16384 * 2 = 32K 字节的 Flash 存储空间
  * - 用于存储电机的校准数据，提高控制精度
  */
const int32_t RESOLUTION = ((int32_t) ((0x00000001U) << 14));