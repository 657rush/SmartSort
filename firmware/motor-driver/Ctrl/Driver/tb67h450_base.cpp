/**
  ******************************************************************************
  * @file    tb67h450_base.cpp
  * @brief   TB67H450驱动器基类实现文件
  * @details 实现FOC矢量计算、休眠和刹车功能
  ******************************************************************************
  */

#include "tb67h450_base.h"
#include "sin_map.h"

/**
  * @brief 初始化驱动器
  * @details 调用GPIO和PWM初始化函数
  */
void TB67H450Base::Init()
{
    InitGpio();
    InitPwm();
}

/**
  * @brief 设置FOC电流矢量
  * @param _directionInCount 电角度方向（0~1023）
  * @param _current_mA 目标电流（毫安）
  *
  * FOC计算流程：
  * 1. 计算A/B相的正弦表索引（相差90度）
  * 2. 获取对应的正弦值
  * 3. 将电流值转换为12位DAC值
  * 4. 计算两相的实际驱动电压
  * 5. 根据正弦值符号设置IN引脚方向
  */
void TB67H450Base::SetFocCurrentVector(uint32_t _directionInCount, int32_t _current_mA)
{
    /**
     * 计算正弦表索引
     * A相和B相相差256个索引点（90度）
     * 索引范围：0 ~ 1023（10位）
     */
    phaseB.sinMapPtr = (_directionInCount) & (0x000003FF);  // 0~1023
    phaseA.sinMapPtr = (phaseB.sinMapPtr + (256)) & (0x000003FF);

    // 获取正弦值（-4096 ~ +4096）
    phaseA.sinMapData = sin_pi_m2[phaseA.sinMapPtr];
    phaseB.sinMapData = sin_pi_m2[phaseB.sinMapPtr];

    /**
     * 电流值转换为DAC值
     * 公式：dac_reg = current_mA * 5083 / 4096
     * 5083 = 3300 * 1557 / 1000 (校准系数)
     */
    uint32_t dac_reg = abs(_current_mA);
    dac_reg = (uint32_t) (dac_reg * 5083) >> 12;  // 12位缩放
    dac_reg = dac_reg & (0x00000FFF);  // 限制12位范围

    /**
     * 计算两相DAC值
     * DAC_A = dac_reg * |sin_A| / 4096
     * DAC_B = dac_reg * |sin_B| / 4096
     * 使用右移12位代替除法
     */
    phaseA.dacValue12Bits =
            (uint32_t) (dac_reg * abs(phaseA.sinMapData)) >> sin_pi_m2_dpiybit;
    phaseB.dacValue12Bits =
            (uint32_t) (dac_reg * abs(phaseB.sinMapData)) >> sin_pi_m2_dpiybit;

    // 输出到驱动器
    SetTwoCoilsCurrent(phaseA.dacValue12Bits, phaseB.dacValue12Bits);

    /**
     * 设置A相电流方向
     * 正弦值 > 0：电流正向（A+流出，A-流入）
     * 正弦值 < 0：电流反向（A+流入，A-流出）
     * 正弦值 = 0：短路（快速衰减）
     */
    if (phaseA.sinMapData > 0)
        SetInputA(true, false);   // 正向
    else if (phaseA.sinMapData < 0)
        SetInputA(false, true);  // 反向
    else
        SetInputA(true, true);   // 短路（快速衰减）

    // 设置B相电流方向
    if (phaseB.sinMapData > 0)
        SetInputB(true, false);   // 正向
    else if (phaseB.sinMapData < 0)
        SetInputB(false, true);  // 反向
    else
        SetInputB(true, true);   // 短路（快速衰减）
}

/**
  * @brief 设置两相线圈电流
  * @param _currentA_3300mAIn12Bits A相电流（12位DAC，0~3300mA）
  * @param _currentB_3300mAIn12Bits B相电流（12位DAC，0~3300mA）
  *
  * 硬件说明：
  * - 使用0.1Ω采样电阻
  * - VREF = I * R = I * 0.1V（A在0~3300mA时，VREF在0~3300mV）
  * - DAC输出电压对应VREF电压
  * - 详见TB67H450数据手册第10页
  */
void TB67H450Base::SetTwoCoilsCurrent(uint16_t _currentA_3300mAIn12Bits, uint16_t _currentB_3300mAIn12Bits)
{
    /*
     * 12位DAC值映射到0~3300mA：
     * - 0x000 = 0mA
     * - 0xFFF = 3300mA
     *
     * 由于使用0.1Ω电阻：
     * - VREF = I * 0.1V
     * - DAC输出电压 = VREF
     */
    DacOutputVoltage(_currentA_3300mAIn12Bits, _currentB_3300mAIn12Bits);
}

/**
  * @brief 进入休眠模式
  * @details 关闭输出，使电机停止转动但保持通电
  *
  * 休眠操作：
  * 1. 清零DAC值
  * 2. 关闭两相输出
  * 3. IN引脚设为低电平
  */
void TB67H450Base::Sleep()
{
    phaseA.dacValue12Bits = 0;
    phaseB.dacValue12Bits = 0;

    // 关闭DAC输出
    SetTwoCoilsCurrent(phaseA.dacValue12Bits, phaseB.dacValue12Bits);

    // 设置IN引脚为低，停止电流输出
    SetInputA(false, false);
    SetInputB(false, false);
}

/**
  * @brief 刹车模式
  * @details 短路两相线圈，实现快速制动
  *
  * 刹车原理：
  * - 关闭DAC输出（电流为0）
  * - 将IN引脚全部设为高
  * - 这会短路两相线圈，产生反向电动势
  * - 电机动能迅速转化为热能，实现快速停车
  */
void TB67H450Base::Brake()
{
    phaseA.dacValue12Bits = 0;
    phaseB.dacValue12Bits = 0;

    // 关闭DAC输出
    SetTwoCoilsCurrent(phaseA.dacValue12Bits, phaseB.dacValue12Bits);

    // 短路两相线圈实现刹车
    SetInputA(true, true);
    SetInputB(true, true);
}