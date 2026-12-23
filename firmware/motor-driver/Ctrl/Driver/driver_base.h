/**
  ******************************************************************************
  * @file    driver_base.h
  * @brief   驱动器基类头文件
  * @details 定义驱动器抽象接口，提供FOC电流矢量控制基础
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_DRIVER_BASE_H
#define STEPPER_MOTOR_DRIVER_DRIVER_BASE_H

#include <cstdint>

/**
  * @class DriverBase
  * @brief 电机驱动器基类
  * @details 定义驱动器公共接口，所有具体驱动器实现需继承此类
  *
  * 主要功能：
  * - FOC（磁场定向控制）电流矢量输出
  * - 电机休眠/刹车控制
  * - 两相线圈电流控制
  *
  * FOC控制说明：
  * - 将360度电角度细分为N个计数
  * - _directionInCount 表示方向（0 ~ N-1）
  * - 电流范围：0 ~ 3300mA
  */
class DriverBase
{
public:
    /**
     * @brief 初始化驱动器
     */
    virtual void Init() = 0;

    /**
     * @brief 设置FOC电流矢量
     * @param _directionInCount 电角度方向（计数形式，0 ~ N-1）
     * @param _current_mA 目标电流值（毫安，0 ~ 3300mA）
     *
     * FOC控制原理：
     * - 将电角度360度细分为N个计数
     * - 根据方向和电流大小计算两相线圈的电压
     * - 实现正弦波驱动，提高效率并减少振动
     */
    virtual void SetFocCurrentVector(uint32_t _directionInCount, int32_t _current_mA) = 0;

    /**
     * @brief 进入休眠模式
     * @details 关闭输出，使电机停止转动但保持通电
     */
    virtual void Sleep() = 0;

    /**
     * @brief 刹车模式
     * @details 短路两相线圈，实现快速制动
     */
    virtual void Brake() = 0;

protected:
    /**
     * @brief 设置两相线圈电流
     * @param _currentA_mA A相电流（毫安）
     * @param _currentB_mA B相电流（毫安）
     * @details 直接设置两相线圈的驱动电流值
     */
    virtual void SetTwoCoilsCurrent(uint16_t _currentA_mA, uint16_t _currentB_mA) = 0;

    /**
     * @brief FOC快速正弦转DAC数据结构
     * @details 用于FOC矢量到DAC值的快速转换
     */
    typedef struct
    {
        uint16_t sinMapPtr;   /**< 正弦表指针（索引） */
        int16_t sinMapData;   /**< 正弦表数据值 */
        uint16_t dacValue12Bits; /**< 12位DAC值 */
    } FastSinToDac_t;

    FastSinToDac_t phaseB{};  /**< B相FOC数据 */
    FastSinToDac_t phaseA{};  /**< A相FOC数据 */
};

#endif //STEPPER_MOTOR_DRIVER_DRIVER_BASE_H