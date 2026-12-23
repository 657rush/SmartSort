/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   This file provides code for the configuration
  *          of the ADC instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "adc.h"

/* USER CODE BEGIN 0 */
#include "math.h"

/**
 * @brief 热敏电阻温度测量参数
 * 
 * 硬件连接 (分压电路):
 *   ┌─────────┐         ┌──────────────────┐         ┌─────────┐
 *   │   VCC   │─────────┤ BALANCE_RESISTOR ├─────────┤Thermistor├────────┐
 *   │  (3.3V) │         │   (3.3kΩ)        │         │ (NTC)   │        │
 *   └─────────┘         └──────────────────┘         └─────────┘        │
 *                                                                    │
 *                                                                    ▼
 *                                                          连接至 ADC 输入引脚 (PA0/PA1)
 *                                                                    │
 *                                                                    ▼
 *                                                                   GND
 * 
 * ADC 测量电压公式: Vout = ADC值 / MAX_ADC * VCC
 * 热敏电阻阻值计算: R_therm = R_balance * (VCC / Vout - 1) = R_balance * (MAX_ADC / ADC - 1)
 * 
 * 温度计算使用 Beta 方程 (Steinhart-Hart 的简化形式):
 *   1/T = 1/T0 + (1/B) * ln(R/R0)
 *   T = (B * T0) / (B + T0 * ln(R/R0))
 * 
 * 其中:
 *   T  = 当前温度 (K)
 *   T0 = 参考温度 = ROOM_TEMP (298.15K = 25°C)
 *   B  = Beta 系数 = BETA (热敏电阻特性参数)
 *   R  = 当前热敏电阻阻值
 *   R0 = 参考阻值 = RESISTOR_ROOM_TEMP (25°C时的阻值)
 */

/* 分压电阻值 (Ω) - 与热敏电阻串联的固定电阻 */
const float BALANCE_RESISTOR = 3300.0;    // 3.3kΩ 分压电阻

/* ADC 最大值 - 12位 ADC, 范围 0-4095 */
const float MAX_ADC = 4095.0;

/* 热敏电阻 Beta 系数 - 热敏电阻 datasheet 提供或通过实验测定
 * Beta 系数描述了热敏电阻阻值随温度变化的速率
 * 不同型号的热敏电阻有不同的 Beta 值 (通常 3000-5000) */
const float BETA = 3455.0;

/* 参考温度 (K) - 室温 25°C = 273.15 + 25 = 298.15K */
const float ROOM_TEMP = 298.15;   // room temperature in Kelvin

/* 热敏电阻在参考温度下的标称阻值 (Ω) - 25°C 时通常为 10kΩ */
const float RESISTOR_ROOM_TEMP = 10000.0;

/* 全局变量 */
/* 电机温度值 (°C) - 由 AdcGetChipTemperature() 计算得到 */
float motor_temperature;

/* ADC DMA 采样缓冲区
 * 维度: [2][12]
 *   [0]: 通道组0 (可能用于 PA0 - POWER_U)
 *   [1]: 通道组1 (可能用于 PA1 - DRV_TEMP)
 *   [0-11]: 每个通道的多个采样值 (用于平滑/滤波)
 * 
 * 注意: 实际使用中只取 [TEMP_GROUP][TEMP_TEMP_DATA] 一个值 */
uint16_t whole_adc_data[2][12];
/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

/* ADC1 init function */
void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&whole_adc_data[0][0], 2);

  /* USER CODE END ADC1_Init 2 */

}

void HAL_ADC_MspInit(ADC_HandleTypeDef* adcHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspInit 0 */

  /* USER CODE END ADC1_MspInit 0 */
    /* ADC1 clock enable */
    __HAL_RCC_ADC1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**ADC1 GPIO Configuration
    PA0-WKUP     ------> ADC1_IN0
    PA1     ------> ADC1_IN1
    */
    GPIO_InitStruct.Pin = POWER_U_Pin|DRV_TEMP_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* ADC1 DMA Init */
    /* ADC1 Init */
    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(adcHandle,DMA_Handle,hdma_adc1);

  /* USER CODE BEGIN ADC1_MspInit 1 */

  /* USER CODE END ADC1_MspInit 1 */
  }
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle)
{

  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspDeInit 0 */

  /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC1_CLK_DISABLE();

    /**ADC1 GPIO Configuration
    PA0-WKUP     ------> ADC1_IN0
    PA1     ------> ADC1_IN1
    */
    HAL_GPIO_DeInit(GPIOA, POWER_U_Pin|DRV_TEMP_Pin);

    /* ADC1 DMA DeInit */
    HAL_DMA_DeInit(adcHandle->DMA_Handle);
  /* USER CODE BEGIN ADC1_MspDeInit 1 */

  /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/**
 * @brief 获取芯片温度 (基于热敏电阻测量)
 * @return 温度值 (°C)
 * 
 * @note 此函数通过 ADC 读取热敏电阻的阻值，然后使用 Beta 方程计算温度
 * 
 * 计算步骤:
 *   1. 从 DMA 缓冲区读取 ADC 值
 *   2. 根据分压电路计算热敏电阻当前阻值:
 *      R_therm = R_balance * (MAX_ADC / ADC_value - 1)
 *   3. 使用 Beta 方程计算温度:
 *      T(K) = (BETA * ROOM_TEMP) / (BETA + ROOM_TEMP * ln(R_therm / RESISTOR_ROOM_TEMP))
 *   4. 将温度从开尔文转换为摄氏度:
 *      T(°C) = T(K) - 273.15
 * 
 * 示例计算:
 *   假设 ADC 值 = 2048 (约一半)
 *   R_therm = 3300 * (4095/2048 - 1) = 3300 * (2 - 1) = 3300 Ω
 *   这表示热敏电阻当前阻值为 3.3kΩ，温度低于 25°C
 */
float AdcGetChipTemperature()
{
    float rThermistor = 0;            // 热敏电阻当前阻值 (Ω)
    float tKelvin     = 0;            // 温度 (开尔文)
    float tempVal = 0;                // 最终温度值 (摄氏度)

    // 从 DMA 缓冲区获取 ADC 采样值
    float adcVal = (float) whole_adc_data[TEMP_GROUP][TEMP_TEMP_DATA];

    // 防止 ADC 值为 0 导致除零错误
    if (adcVal <= 0 || adcVal >= MAX_ADC)
    {
        return -999.0;  // 返回错误值
    }

    // 步骤1: 根据分压电路计算热敏电阻阻值
    // Vout = ADC / MAX_ADC * VCC
    // Vout = VCC * R_therm / (R_balance + R_therm)
    // 推导得: R_therm = R_balance * (VCC/Vout - 1) = R_balance * (MAX_ADC/ADC - 1)
    rThermistor = BALANCE_RESISTOR * ( (MAX_ADC / adcVal) - 1);

    // 步骤2: 使用 Beta 方程计算温度 (单位: K)
    // 公式: 1/T = 1/T0 + (1/B) * ln(R/R0)
    // 推导: T = B * T0 / (B + T0 * ln(R/R0))
    // 注意: 使用 logf() 而不是 log()，因为是单精度浮点数
    tKelvin = (BETA * ROOM_TEMP) /
              (BETA + (ROOM_TEMP * logf(rThermistor / RESISTOR_ROOM_TEMP)));

    // 步骤3: 转换为摄氏度 (减去 273.15)
    tempVal = tKelvin - 273.15;

    return tempVal;
}

/* USER CODE END 1 */

