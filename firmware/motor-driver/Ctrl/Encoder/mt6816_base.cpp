/**
  ******************************************************************************
  * @file    mt6816_base.cpp
  * @brief   MT6816磁编码器基类实现文件
  * @details 实现SPI通信、角度读取和奇偶校验功能
  ******************************************************************************
  */

#include "mt6816_base.h"

/**
  * @brief 初始化编码器
  * @return 校准数据是否有效
  * @details 初始化SPI并检查校准数据有效性
  *
  * 初始化流程：
  * 1. 初始化SPI硬件
  * 2. 读取一次角度
  * 3. 检查校准数据是否全为0xFFFF
  *    - 如果全为0xFFFF：表示没有校准数据
  *    - 否则：校准数据有效
  */
bool MT6816Base::Init()
{
    // 初始化SPI硬件
    SpiInit();

    // 读取一次角度（确保数据就绪）
    UpdateAngle();

    // 检查校准数据有效性
    angleData.rectifyValid = true;
    for (uint32_t i = 0; i < RESOLUTION; i++)
    {
        // 如果任何数据为0xFFFF，表示未校准
        if (quickCaliDataPtr[i] == 0xFFFF)
            angleData.rectifyValid = false;
    }

    return angleData.rectifyValid;
}

/**
  * @brief 更新角度值
  * @return 校准后的角度值
  *
  * SPI通信协议：
  * - 命令格式：0x80 | 寄存器地址
  * - 寄存器0x03：角度低8位
  * - 寄存器0x04：角度高6位 + 状态位
  *
  * 数据格式（16位）：
  * - bit[15:8]：寄存器0x03数据（低8位角度）
  * - bit[7:2]：寄存器0x04数据（高6位角度）
  * - bit[1]：无磁铁标志（noMag）
  * - bit[0]：保留
  *
  * 校验流程：
  * 1. 发送两次SPI请求（0x83, 0x84）
  * 2. 接收16位原始数据
  * 3. 合并高低8位
  * 4. 进行奇偶校验（确保数据正确）
  * 5. 提取14位角度值
  * 6. 通过校准查找表转换为校准后角度
  */
uint16_t MT6816Base::UpdateAngle()
{
    /**
     * 构造SPI命令：
     * - 0x80 | 0x03 = 0x83（读角度低8位）
     * - 0x80 | 0x04 = 0x84（读角度高6位+状态）
     */
    dataTx[0] = (0x80 | 0x03) << 8;  // 命令：读角度低8位
    dataTx[1] = (0x80 | 0x04) << 8;  // 命令：读角度高6位

    /**
     * SPI传输（重试最多3次）
     * 使用奇偶校验确保数据正确
     */
    for (uint8_t i = 0; i < 3; i++)
    {
        // 发送命令并接收数据
        dataRx[0] = SpiTransmitAndRead16Bits(dataTx[0]);  // 角度低8位
        dataRx[1] = SpiTransmitAndRead16Bits(dataTx[1]);  // 角度高6位 + 状态

        /**
         * 合并高低8位得到16位原始数据
         * dataRx[0]的低8位是角度 bit[7:0]
         * dataRx[1]的低8位是角度 bit[13:8] + 状态位
         */
        spiRawData.rawData = ((dataRx[0] & 0x00FF) << 8) | (dataRx[1] & 0x00FF);

        /**
         * 奇偶校验
         * 计算数据中1的个数：
         * - 如果1的个数为偶数：校验通过（checksumFlag=true）
         * - 如果1的个数为奇数：校验失败（checksumFlag=false）
         */
        hCount = 0;
        for (uint8_t j = 0; j < 16; j++)
        {
            if (spiRawData.rawData & (0x0001 << j))
                hCount++;
        }

        // 检查校验结果
        if (hCount & 0x01)
        {
            // 奇数个1：校验失败，继续重试
            spiRawData.checksumFlag = false;
        } else
        {
            // 偶数个1：校验成功，退出重试循环
            spiRawData.checksumFlag = true;
            break;
        }
    }

    /**
     * 数据处理
     * 条件：只有校验通过才更新数据
     */
    if (spiRawData.checksumFlag)
    {
        /**
         * 提取14位原始角度
         * rawData格式：bit[15:2] = 角度，bit[1] = noMag，bit[0] = 保留
         */
        spiRawData.rawAngle = spiRawData.rawData >> 2;

        /**
         * 提取无磁铁标志
         * bit[1] = 1：检测不到磁铁
         * bit[1] = 0：磁铁检测正常
         */
        spiRawData.noMagFlag = (bool) (spiRawData.rawData & (0x0001 << 1));
    }

    // 更新输出数据
    angleData.rawAngle = spiRawData.rawAngle;

    /**
     * 校准转换
     * 使用查找表将原始角度转换为校准后角度
     * quickCaliDataPtr[rawAngle] -> rectifiedAngle
     */
    angleData.rectifiedAngle = quickCaliDataPtr[angleData.rawAngle];

    return angleData.rectifiedAngle;
}

/**
  * @brief 检查是否已校准
  * @return true=已校准，false=未校准
  * @details 返回Init()中检查的校准数据有效性结果
  */
bool MT6816Base::IsCalibrated()
{
    return angleData.rectifyValid;
}