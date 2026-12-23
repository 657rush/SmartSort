/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
#include "can.h"

/* USER CODE BEGIN 0 */
#include "common_inc.h"
#include "configurations.h"
#include "interface_can.h"

CanStats_t g_canStats = {0};
/* USER CODE END 0 */

CAN_HandleTypeDef hcan;

/* CAN init function */
void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 4;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_5TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = ENABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */
  /* Filter config, HAL_CAN_Start, notifications, and NVIC enable are deferred
   * to CAN_StartWithNodeId() at the very end of Main(). */
  /* USER CODE END CAN_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN GPIO Configuration
    PB8     ------> CAN_RX
    PB9     ------> CAN_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    __HAL_AFIO_REMAP_CAN1_2();

    /* CAN1 interrupt priorities (NVIC lines are enabled in CAN_StartWithNodeId) */
    HAL_NVIC_SetPriority(USB_HP_CAN1_TX_IRQn, 3, 0);
    HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 3, 0);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 3, 0);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 3, 0);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN GPIO Configuration
    PB8     ------> CAN_RX
    PB9     ------> CAN_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8|GPIO_PIN_9);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USB_HP_CAN1_TX_IRQn);
    HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
HAL_StatusTypeDef CAN_StartWithNodeId(uint8_t nodeId)
{
    uint8_t id4 = nodeId & 0x0FU;
    CAN_FilterTypeDef sFilterConfig = {0};

    /* Bank 0, dual 16-bit IDMASK filters matching standard data frames (IDE=0, RTR=0)
     * and 4-bit node ID in StdId[10:7]:
     *   [15:5] StdId[10:0], [4] RTR, [3] IDE, [2:0] ExtId[17:15]
     *   Mask = (0x780 << 5) | 0x0018 = 0xF018
     */
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;
    sFilterConfig.FilterIdLow = 0x0000U;
    sFilterConfig.FilterMaskIdLow = 0xF018U;             /* Broadcast id=0 */
    sFilterConfig.FilterIdHigh = ((uint32_t)id4 << 12U);
    sFilterConfig.FilterMaskIdHigh = 0xF018U;            /* Unicast id=nodeId */
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    HAL_StatusTypeDef st = HAL_CAN_ConfigFilter(&hcan, &sFilterConfig);
    if (st != HAL_OK)
        return st;

    st = HAL_CAN_Start(&hcan);
    if (st != HAL_OK)
        return st;

    st = HAL_CAN_ActivateNotification(&hcan,
                                      CAN_IT_RX_FIFO0_MSG_PENDING |
                                      CAN_IT_RX_FIFO0_FULL |
                                      CAN_IT_RX_FIFO0_OVERRUN |
                                      CAN_IT_ERROR_WARNING |
                                      CAN_IT_ERROR_PASSIVE |
                                      CAN_IT_BUSOFF |
                                      CAN_IT_ERROR);
    if (st != HAL_OK)
        return st;

    HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);

    return HAL_OK;
}

static CanSendStatus_t CAN_TrySend(const CAN_TxHeaderTypeDef* pHeader, const uint8_t* data)
{
    if (!pHeader || !data)
        return CAN_SEND_ERR;

    /* Mask interrupts with preemption priority >= 3 (leaves prio-0 TIM4 20 kHz FOC unmasked) */
    const uint32_t mask_prio = (3U << (8U - __NVIC_PRIO_BITS));
    uint32_t prev_basepri = __get_BASEPRI();
    if (prev_basepri == 0U || prev_basepri > mask_prio)
    {
        __set_BASEPRI(mask_prio);
        __DSB();
        __ISB();
    }

    CanSendStatus_t res;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U)
    {
        res = CAN_SEND_FULL;
    }
    else
    {
        uint32_t mailbox = 0U;
        HAL_StatusTypeDef st = HAL_CAN_AddTxMessage(&hcan, pHeader, data, &mailbox);
        res = (st == HAL_OK) ? CAN_SEND_OK : CAN_SEND_ERR;
    }

    __set_BASEPRI(prev_basepri);
    __DSB();
    __ISB();

    return res;
}

CanSendStatus_t CAN_SendFromISR(const CAN_TxHeaderTypeDef* pHeader, const uint8_t* data)
{
    CanSendStatus_t st = CAN_TrySend(pHeader, data);
    if (st == CAN_SEND_OK)
        g_canStats.tx_enq++;
    else if (st == CAN_SEND_FULL)
        g_canStats.tx_full++;
    else
        g_canStats.tx_err++;
    return st;
}

CanSendStatus_t CAN_SendBlocking(const CAN_TxHeaderTypeDef* pHeader, const uint8_t* data, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint32_t attempts = 0U;

    for (;;)
    {
        CanSendStatus_t st = CAN_TrySend(pHeader, data);
        if (st == CAN_SEND_OK)
        {
            g_canStats.tx_enq++;
            return CAN_SEND_OK;
        }
        if (st == CAN_SEND_ERR)
        {
            g_canStats.tx_err++;
            return CAN_SEND_ERR;
        }
        if ((++attempts >= 200000U) || ((HAL_GetTick() - start) >= timeout_ms))
        {
            g_canStats.tx_full++;
            return CAN_SEND_FULL;
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* CanHandle)
{
    CAN_RxHeaderTypeDef rxHdr;
    uint8_t rxBuf[8];

    while (HAL_CAN_GetRxFifoFillLevel(CanHandle, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(CanHandle, CAN_RX_FIFO0, &rxHdr, rxBuf) != HAL_OK)
        {
            g_canStats.err_other++;
            break;
        }

        g_canStats.rx_frames++;

        if (rxHdr.IDE != CAN_ID_STD || rxHdr.RTR != CAN_RTR_DATA || rxHdr.DLC > 8U)
        {
            g_canStats.rx_invalid++;
            continue;
        }

        uint8_t id = (uint8_t)(rxHdr.StdId >> 7U);
        uint8_t cmd = (uint8_t)(rxHdr.StdId & 0x7FU);

        if (id == 0U || id == (uint8_t)boardConfig.canNodeId)
        {
            OnReceivedCANCommand(cmd, rxBuf, rxHdr.DLC);
        }
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* CanHandle)
{
    uint32_t err = CanHandle->ErrorCode;

    g_canStats.err_cb++;
    if (err & HAL_CAN_ERROR_BOF)
        g_canStats.bof++;
    if (err & HAL_CAN_ERROR_EPV)
        g_canStats.epv++;
    if (err & HAL_CAN_ERROR_EWG)
        g_canStats.ewg++;
    if (err & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
        g_canStats.rx_ovr++;
    if (err & ~(HAL_CAN_ERROR_BOF | HAL_CAN_ERROR_EPV | HAL_CAN_ERROR_EWG |
                HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
        g_canStats.err_other++;

    CanHandle->ErrorCode = HAL_CAN_ERROR_NONE;
}
/* USER CODE END 1 */
