/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file provides all the function prototypes for
  *          the can.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    CAN_SEND_OK   = 0,
    CAN_SEND_FULL = 1,
    CAN_SEND_ERR  = 2
} CanSendStatus_t;

typedef struct {
    volatile uint32_t rx_frames;
    volatile uint32_t rx_invalid;
    volatile uint32_t rx_dlc_drop;
    volatile uint32_t tx_enq;
    volatile uint32_t tx_full;
    volatile uint32_t tx_err;
    volatile uint32_t err_cb;
    volatile uint32_t bof;
    volatile uint32_t epv;
    volatile uint32_t ewg;
    volatile uint32_t rx_ovr;
    volatile uint32_t err_other;
} CanStats_t;

extern CanStats_t g_canStats;
/* USER CODE END Includes */

extern CAN_HandleTypeDef hcan;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_CAN_Init(void);

/* USER CODE BEGIN Prototypes */
HAL_StatusTypeDef CAN_StartWithNodeId(uint8_t nodeId);
CanSendStatus_t CAN_SendFromISR(const CAN_TxHeaderTypeDef* pHeader, const uint8_t* data);
CanSendStatus_t CAN_SendBlocking(const CAN_TxHeaderTypeDef* pHeader, const uint8_t* data, uint32_t timeout_ms);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */
