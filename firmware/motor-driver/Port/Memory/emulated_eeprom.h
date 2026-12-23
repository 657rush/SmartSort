/**
  ******************************************************************************
  * @file    emulated_eeprom.h
  * @brief   EEPROM 模拟模块的底层接口定义
  * @details 定义基于 STM32 Flash 的 EEPROM 模拟功能的 C 语言接口
  *          支持多种 STM32 系列芯片，提供直接读写和缓冲读写两种模式
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32_EEPROM_H
#define __STM32_EEPROM_H

/* Includes ------------------------------------------------------------------*/

#ifdef __cplusplus
extern "C" {
#include <stm32f103xb.h>
#include <stm32f1xx_hal.h>

#endif

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

/**
 * @brief STM32MP1xx 系列特殊处理
 * @details STM32MP1xx 没有非易失性存储器，使用 RETRAM 模拟
 *          数据仅在 VBAT 供电且从 STANBY 模式唤醒时保持
 *          冷启动时数据会丢失
 */
#if defined(STM32MP1xx)
/* 4kB 大小与 ATMega2560 的 EEPROM 大小相同 */
#ifndef EEPROM_RETRAM_MODE_SIZE
#define EEPROM_RETRAM_MODE_SIZE ((uint32_t)(4*1024))
#endif

/* RETRAM 起始地址为 0x00000000，结束地址为 0x00020000（共 64kB）
 * 默认链接脚本不使用 0x00000298（ISR 向量结束）到 0x00020000 的地址范围
 * 因此可以安全使用此范围，但需确保链接脚本不重叠
 */
#ifndef EEPROM_RETRAM_START_ADDRESS
#define EEPROM_RETRAM_START_ADDRESS (0x00000400UL)
#endif

#define E2END (EEPROM_RETRAM_MODE_SIZE - 1)  // EEPROM 最大地址

#else
/**
 * @brief 非 MP1 系列配置
 * @details 对于没有硬件 EEPROM 的 MCU，使用 Flash 模拟
 */
#ifndef FLASH_PAGE_SIZE
/**
 * @def FLASH_PAGE_SIZE
 * @brief 用于 EEPROM 模拟的 Flash 页大小（默认为 1kB）
 * @note 这不是扇区大小，只是 EEPROM 模拟使用的大小
 *       擦除时会擦除整个扇区，因此不要将此扇区用于其他用途
 */
#define FLASH_PAGE_SIZE     ((uint32_t)(1*1024)) /* 1kB page */
#endif

/**
 * @brief 硬件 EEPROM 地址计算
 * @details 如果 MCU 有硬件 EEPROM（如 STM32L4/L5 系列），使用硬件 EEPROM
 */
#if defined(DATA_EEPROM_BASE) || defined(FLASH_EEPROM_BASE)

#if defined (DATA_EEPROM_END)
#define E2END (DATA_EEPROM_END - DATA_EEPROM_BASE)
#elif defined (DATA_EEPROM_BANK2_END)
/* 假设有两个连续的 bank */
#define DATA_EEPROM_END DATA_EEPROM_BANK2_END
#define E2END (DATA_EEPROM_BANK2_END - DATA_EEPROM_BASE)
#elif defined (FLASH_EEPROM_END)
#define DATA_EEPROM_BASE FLASH_EEPROM_BASE
#define DATA_EEPROM_END FLASH_EEPROM_END
#define E2END (DATA_EEPROM_END - DATA_EEPROM_BASE)
#endif /* __EEPROM_END */

/**
 * @brief 模拟 EEPROM 地址计算
 * @details 对于没有硬件 EEPROM 的 MCU（如 STM32F1），使用 Flash 最后一页模拟
 */
#else /* _EEPROM_BASE */
#define E2END (FLASH_PAGE_SIZE - 1)
#endif /* _EEPROM_BASE */

#endif

/* Exported macro ------------------------------------------------------------*/
/* Exported functions ------------------------------------------------------- */

/**
 * @brief 从模拟 EEPROM 读取一个字节
 * @param pos EEPROM 地址（0 ~ E2END）
 * @return 读取的字节值
 */
uint8_t eeprom_read_byte(uint32_t pos);

/**
 * @brief 向模拟 EEPROM 写入一个字节
 * @param pos EEPROM 地址（0 ~ E2END）
 * @param value 要写入的字节值
 */
void eeprom_write_byte(uint32_t pos, uint8_t value);

/**
 * @brief 缓冲模式相关函数（仅在没有硬件 EEPROM 时可用）
 */
#if !defined(DATA_EEPROM_BASE)

/**
 * @brief 将 Flash 数据加载到 RAM 缓冲区
 * @details 初始化时调用，将 Flash 中的 EEPROM 数据复制到 RAM 缓冲区
 */
void eeprom_buffer_fill();

/**
 * @brief 将 RAM 缓冲区数据刷新到 Flash
 * @details 将缓冲区中的所有数据写入 Flash，需要先擦除 Flash 页
 */
void eeprom_buffer_flush();

/**
 * @brief 从 RAM 缓冲区读取一个字节
 * @param pos EEPROM 地址（0 ~ E2END）
 * @return 读取的字节值
 */
uint8_t eeprom_buffered_read_byte(uint32_t pos);

/**
 * @brief 向 RAM 缓冲区写入一个字节
 * @param pos EEPROM 地址（0 ~ E2END）
 * @param value 要写入的字节值
 */
void eeprom_buffered_write_byte(uint32_t pos, uint8_t value);

#endif /* ! DATA_EEPROM_BASE */

#ifdef __cplusplus
}

#endif
#endif /* __STM32_EEPROM_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/