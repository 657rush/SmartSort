
/* Includes ------------------------------------------------------------------*/

#include "common_inc.h"

/* Private defines -----------------------------------------------------------*/
/* Private macros ------------------------------------------------------------*/
/* Private typedef -----------------------------------------------------------*/
/* Global constant data ------------------------------------------------------*/
/* Global variables ----------------------------------------------------------*/
/* Private constant data -----------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
volatile bool endpointListValid = false;
/* Private function prototypes -----------------------------------------------*/
/* Function implementations --------------------------------------------------*/
// @brief Sends a line on the specified output.

osThreadId_t commTaskHandle;
const osThreadAttr_t commTask_attributes = {
    .name = "commTask",
    .stack_size = 2048,
    .priority = (osPriority_t) osPriorityNormal,
};

void InitCommunication(void)
{
    // Start command handling thread
    printf("[Comm] InitCommunication: creating commTask thread...\r\n");
    commTaskHandle = osThreadNew(CommunicationTask, nullptr, &commTask_attributes);

    if (commTaskHandle == nullptr)
    {
        printf("[Comm] InitCommunication: ERROR - osThreadNew returned NULL!\r\n");
        return;
    }

    printf("[Comm] InitCommunication: waiting for endpointListValid...\r\n");
    uint32_t wait_count = 0;
    while (!endpointListValid)
    {

        if (++wait_count % 1000 == 0)
        {
            // 每隔约1秒打印一次，提示仍在等待
            printf("[Comm] InitCommunication: still waiting... count=%lu\r\n", wait_count);
        }
        osDelay(1);
    }
    printf("[Comm] InitCommunication: endpointListValid set, exit\r\n");
}

extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
osThreadId_t usbIrqTaskHandle;

void UsbDeferredInterruptTask(void* ctx)
{
    (void) ctx; // unused parameter

    for (;;)
    {
        // Wait for signalling from USB interrupt (OTG_FS_IRQHandler)
        osStatus semaphore_status = osSemaphoreAcquire(sem_usb_irq, osWaitForever);
        if (semaphore_status == osOK)
        {
            // We have a new incoming USB transmission: handle it
            HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
            // Let the irq (OTG_FS_IRQHandler) fire again.
            HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
        }
    }
}

// Thread to handle deffered processing of USB interrupt, and
// read commands out of the UART DMA circular buffer
void CommunicationTask(void* ctx)
{
    (void) ctx; // unused parameter

    printf("[CommTask] CommunicationTask: calling StartUartServer...\r\n");
    StartUartServer();
    printf("[CommTask] CommunicationTask: StartUartServer done\r\n");

//    StartUsbServer();
    printf("[CommTask] CommunicationTask: calling StartCanServer(CAN1)...\r\n");
    StartCanServer(CAN1);
    printf("[CommTask] CommunicationTask: StartCanServer(CAN1) done\r\n");
//    StartCanServer(CAN2);

    // Allow main init to continue
    endpointListValid = true;
    printf("[CommTask] CommunicationTask: endpointListValid = true, entering main loop\r\n");

    for (;;)
    {
        printf("[CommTask] CommunicationTask: Nothing to do..\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000)); // nothing to do
    }
}

//extern "C" {
//int _write(int file, const char* data, int len);
//}

// @brief This is what printf calls internally
//int _write(int file, const char* data, int len)
//{
//    usbStreamOutputPtr->process_bytes((const uint8_t*) data, len, nullptr);
//    uart4StreamOutputPtr->process_bytes((const uint8_t*) data, len, nullptr);
//
//    return len;
//}
