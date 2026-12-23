/**
  ******************************************************************************
  * @file    eeprom_interface.h
  * @brief   EEPROM 模拟模块的 C++ 高层接口类
  * @details 提供面向对象的 EEPROM 操作接口，支持字节级读写和对象序列化存储
  *          基于 STM32 Flash 模拟 EEPROM 功能
  ******************************************************************************
  */

#ifndef FlashStorage_STM32_h
#define FlashStorage_STM32_h

// 检查目标平台是否为支持的 STM32 系列
#if !(defined(STM32F0) || defined(STM32F1) || defined(STM32F2) || defined(STM32F3) || defined(STM32F4) || defined(STM32F7) || \
       defined(STM32L0) || defined(STM32L1) || defined(STM32L4) || defined(STM32H7) || defined(STM32G0) || defined(STM32G4) || \
       defined(STM32WB) || defined(STM32MP1) || defined(STM32L5))
#error This code is intended to run on STM32F/L/H/G/WB/MP1 platform! Please check your Tools->Board setting.
#endif

#define FLASH_STORAGE_STM32_VERSION     "FlashStorage_STM32 v1.1.0"

// 仅在没有硬件 EEPROM 的 MCU 上使用模拟 EEPROM
#if !defined(DATA_EEPROM_BASE)

#include "emulated_eeprom.h"

/**
 * @class EEPROM
 * @brief EEPROM 模拟类，提供类似 Arduino EEPROM 的 API 接口
 * @details 通过 RAM 缓冲区实现字节级读写，支持延迟提交以延长 Flash 寿命
 */
class EEPROM
{
public:
    /**
     * @brief 构造函数
     * @details 初始化成员变量，设置默认状态
     */
    EEPROM() : _initialized(false), _dirtyBuffer(false), _commitASAP(true), _validEEPROM(true)
    {}

    /**
     * @brief 从 EEPROM 读取一个字节
     * @param address EEPROM 地址（0 ~ E2END）
     * @return 读取的字节值
     */
    uint8_t read(int address)
    {
        // 如果尚未初始化，先加载 Flash 数据到缓冲区
        if (!_initialized)
            init();

        return eeprom_buffered_read_byte(address);
    }

    /**
     * @brief 更新 EEPROM 中的一个字节（智能更新）
     * @param address EEPROM 地址（0 ~ E2END）
     * @param value 要写入的值
     * @details 仅当值与当前值不同时才写入，减少不必要的 Flash 操作
     */
    void update(int address, uint8_t value)
    {
        if (!_initialized)
            init();

        // 只有当值不同时才标记为脏数据并写入缓冲区
        if (eeprom_buffered_read_byte(address) != value)
        {
            _dirtyBuffer = true;
            eeprom_buffered_write_byte(address, value);
        }
    }

    /**
     * @brief 写入一个字节到 EEPROM
     * @param address EEPROM 地址（0 ~ E2END）
     * @param value 要写入的值
     * @details 内部调用 update() 实现智能写入
     */
    void write(int address, uint8_t value)
    {
        update(address, value);
    }

    /**
     * @brief 从 EEPROM 读取任意类型的对象
     * @tparam T 要读取的对象类型
     * @param _offset EEPROM 起始地址
     * @param _t 用于接收数据的对象引用
     * @return 对象引用
     */
    template<typename T>
    T &get(int _offset, T &_t)
    {
        // 如果尚未初始化，先加载 Flash 数据到缓冲区
        if (!_initialized)
            init();

        uint16_t offset = _offset;
        uint8_t* _pointer = (uint8_t*) &_t;

        // 逐字节复制数据到对象
        for (uint16_t count = sizeof(T); count; --count, ++offset)
        {
            *_pointer++ = eeprom_buffered_read_byte(offset);
        }

        return _t;
    }

    /**
     * @brief 写入任意类型的对象到 EEPROM
     * @tparam T 要写入的对象类型
     * @param idx EEPROM 起始地址
     * @param t 要写入的对象
     * @return 对象引用
     */
    template<typename T>
    const T &put(int idx, const T &t)
    {
        // 如果尚未初始化，先加载 Flash 数据到缓冲区
        if (!_initialized)
            init();

        uint16_t offset = idx;
        const uint8_t* _pointer = (const uint8_t*) &t;

        // 逐字节写入对象数据到缓冲区
        for (uint16_t count = sizeof(T); count; --count, ++offset)
        {
            eeprom_buffered_write_byte(offset, *_pointer++);
        }

        // 根据 commitASAP 标志决定是否立即刷新到 Flash
        if (_commitASAP)
        {
            // 立即保存缓冲区数据到 Flash
            eeprom_buffer_flush();
            _dirtyBuffer = false;
            _validEEPROM = true;
        } else
        {
            // 延迟保存，标记缓冲区为脏数据，等待后续 commit() 调用
            _dirtyBuffer = true;
        }

        return t;
    }

    /**
     * @brief 检查 EEPROM 数据是否有效
     * @return true: 数据有效（至少写入过一次）, false: 无效
     */
    bool isValid()
    {
        return _validEEPROM;
    }

    /**
     * @brief 将缓冲区中的数据提交到 Flash
     * @details 将所有待写入的数据从 RAM 缓冲区刷新到 Flash
     *          注意：每次 commit 都会擦除 Flash 页，会影响 Flash 寿命
     */
    void commit()
    {
        if (!_initialized)
            init();

        // 只有当缓冲区有脏数据时才执行刷新
        if (_dirtyBuffer)
        {
            eeprom_buffer_flush();
            _dirtyBuffer = false;
            _validEEPROM = true;
        }
    }

    /**
     * @brief 获取 EEPROM 的总容量
     * @return EEPROM 字节数（E2END + 1）
     */
    uint16_t length()
    { return E2END + 1; }

    /**
     * @brief 设置是否立即提交模式
     * @param value true: 写入后立即刷新到 Flash, false: 延迟提交
     */
    void setCommitASAP(bool value = true)
    { _commitASAP = value; }

    /**
     * @brief 获取当前提交模式
     * @return 当前的 commitASAP 设置
     */
    bool getCommitASAP()
    { return _commitASAP; }

private:
    /**
     * @brief 初始化函数
     * @details 将 Flash 中的数据加载到 RAM 缓冲区
     */
    void init()
    {
        eeprom_buffer_fill();
        _initialized = true;
    }

    bool _initialized;      ///< 是否已初始化（Flash 数据是否已加载到缓冲区）
    bool _dirtyBuffer;      ///< 缓冲区是否有未提交的数据
    bool _commitASAP;       ///< 是否立即提交（写入后立即刷新到 Flash）
    bool _validEEPROM;      ///< EEPROM 数据是否有效
};


#else
// 如果 MCU 有硬件 EEPROM，直接包含标准 EEPROM 头文件
#include "EEPROM.h"

#endif    // #if !defined(DATA_EEPROM_BASE)

#endif    //#ifndef FlashAsEEPROM_SAMD_h