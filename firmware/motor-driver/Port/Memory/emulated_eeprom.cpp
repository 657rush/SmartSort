/**
  ******************************************************************************
  * @file    emulated_eeprom.cpp
  * @brief   EEPROM 模拟模块的实现文件
  * @details 实现基于 STM32 Flash 的 EEPROM 模拟功能
  *          支持多种 STM32 系列芯片，包含缓冲区管理和 Flash 编程逻辑
  ******************************************************************************
  */

#ifndef __STM32_EEPROM_HPP
#define __STM32_EEPROM_HPP

#include <string.h>
#include "emulated_eeprom.h"

#ifdef __cplusplus
extern "C" {

#endif

// ==================== Flash 地址配置 ====================

/**
 * @brief 配置 Flash Bank 编号
 * @details 根据不同 STM32 系列选择合适的 Flash Bank
 *          默认使用 Bank 1，对于有双 Bank 的 MCU 可使用 Bank 2
 */
#if !defined(FLASH_BANK_NUMBER) && \
    (defined(STM32F0xx) || defined(STM32F1xx) || defined(STM32G4xx) || \
     defined(STM32H7xx) || defined(STM32L4xx) || defined(STM32L5xx))

#if defined(STM32F0xx)
#define FLASH_BANK_1 1U  // STM32F0xx 没有定义 FLASH_BANK_1，手动定义
#endif

#if defined(FLASH_BANK_2)
#define FLASH_BANK_NUMBER   FLASH_BANK_2
#else
#define FLASH_BANK_NUMBER   FLASH_BANK_1
#endif /* FLASH_BANK_2 */

#ifndef FLASH_BANK_NUMBER
#error "FLASH_BANK_NUMBER could not be defined"
#endif
#endif /* !FLASH_BANK_NUMBER */

/**
 * @brief 配置 Flash 数据扇区（适用于使用扇区擦除的 MCU）
 * @details STM32F2/F4/F7/H7 系列使用扇区而非页
 */
#if defined(STM32F2xx) || defined(STM32F4xx) || defined(STM32F7xx) || \
    defined(STM32H7xx)

#if !defined(FLASH_DATA_SECTOR)
#define FLASH_DATA_SECTOR   ((uint32_t)(FLASH_SECTOR_TOTAL - 1))  // 使用最后一个扇区
#else
#ifndef FLASH_BASE_ADDRESS
#error "FLASH_BASE_ADDRESS have to be defined when FLASH_DATA_SECTOR is defined"
#endif
#endif /* !FLASH_DATA_SECTOR */
#endif /* STM32F2xx || STM32F4xx || STM32F7xx */

/**
 * @brief 配置 Flash 页编号（适用于使用页擦除的 MCU）
 * @details STM32G0/G4/L4/L5/WB 系列使用页编号
 */
#if !defined(FLASH_PAGE_NUMBER) && \
    (defined (STM32G0xx) || defined(STM32G4xx) || defined (STM32L4xx) || \
     defined (STM32L5xx) || defined(STM32WBxx))

#define FLASH_PAGE_NUMBER   ((uint32_t)((FLASH_SIZE / FLASH_PAGE_SIZE) - 1))  // 使用最后一页
#endif /* !FLASH_PAGE_NUMBER */

/**
 * @brief 配置 Flash 结束地址
 * @details 根据不同 MCU 系列计算 Flash 结束地址
 */
#if !defined(FLASH_END)

#if defined (STM32F0xx) || defined (STM32F1xx)
// F0/F1 系列根据 Bank 选择结束地址
#if defined (FLASH_BANK2_END) && (FLASH_BANK_NUMBER == FLASH_BANK_2)
#define FLASH_END  FLASH_BANK2_END
#elif defined (FLASH_BANK1_END) && (FLASH_BANK_NUMBER == FLASH_BANK_1)
#define FLASH_END  FLASH_BANK1_END
#endif

#elif defined (STM32F3xx)
// F3 系列需要读取 Flash 大小寄存器来确定结束地址
static inline uint32_t get_flash_end(void)
{
  uint32_t size;
  switch ((*((uint16_t *)FLASH_SIZE_DATA_REGISTER))) {
    case 0x200U:  // 512KB
      size = 0x0807FFFFU;
      break;
    case 0x100U:  // 256KB
      size = 0x0803FFFFU;
      break;
    case 0x80U:   // 128KB
      size = 0x0801FFFFU;
      break;
    case 0x40U:   // 64KB
      size = 0x0800FFFFU;
      break;
    case 0x20U:   // 32KB
      size = 0x08007FFFU;
      break;
    default:      // 默认 16KB
      size = 0x08003FFFU;
      break;
  }
  return size;
}
#define FLASH_END  get_flash_end()

#elif defined(STM32G0xx) || defined(STM32G4xx) || defined (STM32L4xx) || \
      defined (STM32L5xx) || defined(STM32WBxx)
// G0/G4/L4/L5/WB 系列根据页编号计算结束地址
#define FLASH_END  ((uint32_t)(FLASH_BASE + (((FLASH_PAGE_NUMBER +1) * FLASH_PAGE_SIZE))-1))

#elif defined(EEPROM_RETRAM_MODE)
// MP1 系列使用 RETRAM
#define FLASH_END  ((uint32_t)(EEPROM_RETRAM_START_ADDRESS + EEPROM_RETRAM_MODE_SIZE -1))

#elif defined(DATA_EEPROM_END)
// 有硬件 EEPROM 的 MCU
#define FLASH_END DATA_EEPROM_END
#endif

#ifndef FLASH_END
#error "FLASH_END could not be defined"
#endif
#endif /* FLASH_END */

/**
 * @brief 配置 EEPROM 模拟使用的 Flash 起始地址
 * @details 默认使用 Flash 最后一页，避免覆盖程序代码
 */
#ifndef FLASH_BASE_ADDRESS
#if defined(EEPROM_RETRAM_MODE)
#define FLASH_BASE_ADDRESS  EEPROM_RETRAM_START_ADDRESS
#else
#define FLASH_BASE_ADDRESS  ((uint32_t)((FLASH_END + 1) - FLASH_PAGE_SIZE))
#endif

#ifndef FLASH_BASE_ADDRESS
#error "FLASH_BASE_ADDRESS could not be defined"
#endif
#endif /* FLASH_BASE_ADDRESS */

/**
 * @brief RAM 缓冲区定义
 * @details 用于存储 EEPROM 数据的 RAM 缓冲区
 *          8 字节对齐以支持 64 位操作
 */
#if !defined(DATA_EEPROM_BASE)
static uint8_t eeprom_buffer[E2END + 1] __attribute__((aligned(8))) = {0};
#endif

// ==================== 核心函数实现 ====================

/**
  * @brief 从模拟 EEPROM 读取一个字节
  * @param pos : EEPROM 地址（0 ~ E2END）
  * @retval byte : 读取的字节值
  */
uint8_t eeprom_read_byte(const uint32_t pos)
{
#if defined(DATA_EEPROM_BASE)
    // 有硬件 EEPROM 的情况：直接读取
    __IO uint8_t data = 0;
    if (pos <= (DATA_EEPROM_END - DATA_EEPROM_BASE)) {
      data = *(__IO uint8_t *)(DATA_EEPROM_BASE + pos);
    }
    return (uint8_t)data;
#else
    // 模拟 EEPROM 的情况：先加载缓冲区，再从缓冲区读取
    eeprom_buffer_fill();
    return eeprom_buffered_read_byte(pos);
#endif /* _EEPROM_BASE */
}

/**
  * @brief 向模拟 EEPROM 写入一个字节
  * @param pos : EEPROM 地址（0 ~ E2END）
  * @param value : 要写入的字节值
  * @retval none
  */
void eeprom_write_byte(uint32_t pos, uint8_t value)
{
#if defined(DATA_EEPROM_BASE)
    // 有硬件 EEPROM 的情况：直接写入
    if (pos <= (DATA_EEPROM_END - DATA_EEPROM_BASE)) {
      if (HAL_FLASHEx_DATAEEPROM_Unlock() == HAL_OK) {
        HAL_FLASHEx_DATAEEPROM_Program(FLASH_TYPEPROGRAMDATA_BYTE, (pos + DATA_EEPROM_BASE), (uint32_t)value);
        HAL_FLASHEx_DATAEEPROM_Lock();
      }
    }
#else
    // 模拟 EEPROM 的情况：写入缓冲区后立即刷新到 Flash
    eeprom_buffered_write_byte(pos, value);
    eeprom_buffer_flush();
#endif /* _EEPROM_BASE */
}

// ==================== 缓冲区操作函数 ====================

#if !defined(DATA_EEPROM_BASE)

/**
  * @brief 从 RAM 缓冲区读取一个字节
  * @param pos : EEPROM 地址（0 ~ E2END）
  * @retval byte : 读取的字节值
  */
uint8_t eeprom_buffered_read_byte(const uint32_t pos)
{
    return eeprom_buffer[pos];
}

/**
  * @brief 向 RAM 缓冲区写入一个字节
  * @param pos : EEPROM 地址（0 ~ E2END）
  * @param value : 要写入的字节值
  * @retval none
  */
void eeprom_buffered_write_byte(uint32_t pos, uint8_t value)
{
    eeprom_buffer[pos] = value;
}

/**
  * @brief 将 Flash 数据加载到 RAM 缓冲区
  * @param none
  * @retval none
  */
void eeprom_buffer_fill(void)
{
    // 使用 memcpy 将 Flash 数据复制到 RAM 缓冲区
    memcpy(eeprom_buffer, (uint8_t*) (FLASH_BASE_ADDRESS), E2END + 1);
}

/**
 * @brief RETRAM 模式下的缓冲区刷新
 * @details RETRAM 可直接写入，无需擦除操作
 */
#if defined(EEPROM_RETRAM_MODE)

void eeprom_buffer_flush(void)
{
  memcpy((uint8_t *)(FLASH_BASE_ADDRESS), eeprom_buffer, E2END + 1);
}

#else /* defined(EEPROM_RETRAM_MODE) */

/**
  * @brief 将 RAM 缓冲区数据刷新到 Flash（标准模式）
  * @details 执行完整的 Flash 擦除和编程操作
  *          流程：解锁 Flash -> 擦除页 -> 编程数据 -> 锁定 Flash
  */
void eeprom_buffer_flush(void)
{
    FLASH_EraseInitTypeDef EraseInitStruct;  // Flash 擦除初始化结构体
    uint32_t offset = 0;                      // 缓冲区偏移量
    uint32_t address = FLASH_BASE_ADDRESS;    // Flash 编程起始地址
    uint32_t address_end = FLASH_BASE_ADDRESS + E2END;  // Flash 编程结束地址

    // ==================== 支持页擦除的 MCU（F0/F1/F3/G0/G4/L4/L5/WB） ====================
#if defined (STM32F0xx) || defined (STM32F1xx) || defined (STM32F3xx) || \
    defined (STM32G0xx) || defined (STM32G4xx) || \
    defined (STM32L4xx) || defined (STM32L5xx) || defined (STM32WBxx)

    uint32_t pageError = 0;  // 页擦除错误码
    uint64_t data = 0;       // 用于存储 64 位数据（双字编程）

    // 配置擦除参数
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;  // 页擦除模式

#if defined (STM32F1xx) || defined (STM32G4xx) || defined (STM32L4xx) || \
    defined (STM32L5xx)
    EraseInitStruct.Banks = FLASH_BANK_NUMBER;  // 指定 Bank
#endif

#if defined (STM32G0xx) || defined (STM32G4xx) || defined (STM32L4xx) || \
    defined (STM32L5xx) || defined (STM32WBxx)
    EraseInitStruct.Page = FLASH_PAGE_NUMBER;   // 指定页编号
#else
    EraseInitStruct.PageAddress = FLASH_BASE_ADDRESS;  // 指定页地址
#endif

    EraseInitStruct.NbPages = 1;  // 擦除页数

    // 解锁 Flash 并执行擦除和编程
    if (HAL_FLASH_Unlock() == HAL_OK)
    {
        // 清除所有 Flash 错误标志
#if defined (STM32G0xx) || defined (STM32G4xx) || defined (STM32L4xx) || \
      defined (STM32L5xx) || defined (STM32WBxx)
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
#else
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR | FLASH_FLAG_PGERR);
#endif

        // 执行页擦除
        if (HAL_FLASHEx_Erase(&EraseInitStruct, &pageError) == HAL_OK)
        {
            // 逐双字写入数据（每次写入 8 字节）
            while (address <= address_end)
            {
                data = *((uint64_t*) ((uint8_t*) eeprom_buffer + offset));

                if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address, data) == HAL_OK)
                {
                    address += 8;
                    offset += 8;
                } else
                {
                    address = address_end + 1;  // 写入失败，退出循环
                }
            }
        }
        HAL_FLASH_Lock();  // 锁定 Flash
    }

#else
    // ==================== 支持扇区擦除的 MCU（F2/F4/F7/H7） ====================
    uint32_t SectorError = 0;

#if defined(STM32H7xx)
    uint64_t data[4] = {0x0000};  // H7 使用 256 位编程
#else
    uint32_t data = 0;             // 其他系列使用 32 位编程
#endif

    // 配置擦除参数
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_SECTORS;  // 扇区擦除模式

#if defined(STM32H7xx)
    EraseInitStruct.Banks = FLASH_BANK_NUMBER;
#endif

    EraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3;  // 电压范围 3
    EraseInitStruct.Sector = FLASH_DATA_SECTOR;            // 指定扇区
    EraseInitStruct.NbSectors = 1;                         // 擦除扇区数

    // 解锁 Flash 并执行擦除和编程
    HAL_FLASH_Unlock();

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) == HAL_OK)
    {
        // 逐字写入数据
        while (address <= address_end)
        {
#if defined(STM32H7xx)
            // H7 系列：256 位编程（32 字节）
            memcpy(&data, eeprom_buffer + offset, 8 * sizeof(uint32_t));
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, address, (uint32_t)data) == HAL_OK) {
              address += 32;
              offset += 32;
#else
            // 其他系列：32 位编程（4 字节）
            memcpy(&data, eeprom_buffer + offset, sizeof(uint32_t));
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address, data) == HAL_OK)
            {
                address += 4;
                offset += 4;
#endif
            } else
            {
                address = address_end + 1;  // 写入失败，退出循环
            }
        }
    }
    HAL_FLASH_Lock();  // 锁定 Flash
#endif
}

#endif /* defined(EEPROM_RETRAM_MODE) */

#endif /* ! DATA_EEPROM_BASE */

#ifdef __cplusplus
}
#endif
#endif

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/