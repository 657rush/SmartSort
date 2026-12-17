/**
 * @file rgb.hpp
 * @brief WS2812 RGB LED灯带驱动 - 通过PWM DMA控制WS2812可寻址LED
 *
 * 使用TIM2通道4的PWM DMA输出模拟WS2812通信协议时序。
 * 支持多种灯光效果：彩虹、渐变、闪烁、纯色。
 * 最多支持 MAX_LED=12 个LED灯珠。
 */

#ifndef REF_STM32F4_RGB_H
#define REF_STM32F4_RGB_H

#include <cstdint>
#include <tim.h>
#include <math.h>

/** @brief 最大支持的LED数量 */
#define MAX_LED 12

/** @brief 是否启用亮度调节功能（0=禁用，1=启用） */
#define USE_BRIGHTNESS 0

/** @brief 圆周率常量 */
#define PI               3.14159265358979f

/**
 * @brief RGB LED灯带控制类
 *
 * 通过PWM DMA方式驱动WS2812/SK6812系列可寻址RGB LED灯带。
 * 使用TIM2通道4输出PWM，通过DMA传输的占空比数据模拟WS2812的1码和0码时序。
 * 每帧数据包含24位颜色（GRB顺序）+ 复位信号。
 */
class RGB
{
private:
    uint8_t LED_Data[MAX_LED][4];       /**< LED颜色数据数组 [LED索引][0:索引, 1:绿, 2:红, 3:蓝] */
    uint8_t LED_Mod[MAX_LED][4];        /**< 经过亮度调节后的LED颜色数据 */
    uint32_t pwmData[(24*MAX_LED)+50];  /**< PWM占空比数据缓冲区（24位/灯 + 50个复位位） */
    uint16_t  effStep = 0;              /**< 效果动画步进计数器 */

public:
    uint8_t  data_sentflag = 0;         /**< DMA发送完成标志（由中断回调设置） */

    /** @brief RGB灯光效果样式枚举 */
    enum Rgb_style_t
    {
        RAINBOW,    /**< 彩虹渐变效果 */
        FADE,       /**< 呼吸灯渐变效果 */
        BLINK,      /**< 闪烁效果 */
        ALLRed,     /**< 全部红色 */
        ALLGreen,   /**< 全部绿色 */
        ALLBlue,    /**< 全部蓝色 */
        ALLOff      /**< 全部熄灭 */
    };

    /**
     * @brief 构造函数
     * @param mode 初始化模式（预留，暂未使用）
     */
    RGB(uint8_t mode=0);

    /**
     * @brief 运行指定的灯光效果
     * @param _mode 灯光效果样式，默认为RAINBOW
     */
    void Run(Rgb_style_t _mode = RAINBOW);

    /**
     * @brief DMA发送完成中断回调
     * @param flag 中断标志
     */
    void Interrupt(uint8_t flag);

    /**
     * @brief 设置指定LED的颜色（GRB格式）
     * @param LEDs LED索引（0~MAX_LED-1）
     * @param Red 红色分量 (0~255)
     * @param Green 绿色分量 (0~255)
     * @param Blue 蓝色分量 (0~255)
     */
    void Set_LED (uint8_t LEDs, uint8_t Red, uint8_t Green, uint8_t Blue)
    {
        LED_Data[LEDs][0] = LEDs;
        LED_Data[LEDs][1] = Green;
        LED_Data[LEDs][2] = Red;
        LED_Data[LEDs][3] = Blue;
    }

    /**
     * @brief 设置LED亮度
     * @param brightness 亮度值 (0~45)
     * @note 通过调整视角角度来模拟亮度变化，使用tan函数映射
     *       当 USE_BRIGHTNESS=0 时此功能被禁用
     */
    void Set_Brightness (int brightness)  // 0-45
    {
#if USE_BRIGHTNESS

        if (brightness > 45) brightness = 45;
        for (int i=0; i<MAX_LED; i++)
        {
            LED_Mod[i][0] = LED_Data[i][0];
            for (int j=1; j<4; j++)
            {
                float angle = 105-brightness;  // 角度制
                angle = angle*PI / 180;        // 转换为弧度制
                LED_Mod[i][j] = (LED_Data[i][j])/(tan(angle));
            }
        }

#endif

    }

    /**
     * @brief 通过PWM DMA发送WS2812数据帧
     *
     * 将LED_Data中的颜色数据转换为WS2812时序的PWM占空比数据：
     *   - 1码：占空比 70/105（约2/3）
     *   - 0码：占空比 30/105（约1/3）
     * 帧尾附加30个周期的低电平作为复位信号。
     * 发送完成后等待DMA传输完成中断（data_sentflag）。
     */
    void WS2812_Send (void)
    {
        uint32_t indx=0;
        uint32_t color;
        HAL_StatusTypeDef ret;

        for (int i= 0; i<MAX_LED; i++)
        {
#if USE_BRIGHTNESS
            color = ((LED_Mod[i][1]<<16) | (LED_Mod[i][2]<<8) | (LED_Mod[i][3]));
#else
            color = ((LED_Data[i][1]<<16) | (LED_Data[i][2]<<8) | (LED_Data[i][3]));
#endif
            for (int i=23; i>=0; i--)
            {
                // 1码时序：占空比约2/3
                if (color&(1<<i))
                {
                    pwmData[indx] = 70;  // 2/3 of 105
                }
                // 0码时序：占空比约1/3
                else pwmData[indx] = 30;  // 1/3 of 105
                indx++;
            }

        }

        // 帧间复位信号：发送30个周期的低电平（>50μs）
        for (int i=0; i<30; i++)
        {
            pwmData[indx] = 0;
            indx++;
        }

        ret = HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_4, pwmData, indx);
        if (ret != HAL_OK) {
            data_sentflag = 0;
            return;
        }
        while (!data_sentflag){};  // 等待DMA传输完成
        data_sentflag = 0;
    }

    /**
     * @brief 彩虹渐变效果
     *
     * 在12个LED之间循环显示彩虹色，通过effStep控制颜色相位偏移。
     * 颜色在红-绿-蓝之间平滑过渡。
     */
    void RainBow()
    {
        float factor1, factor2;
        uint16_t ind;
        for(uint16_t j=0;j<MAX_LED;j++) {
            ind = effStep + j * 1;
            switch((int)((ind % 12) / 4)) {
                case 0: factor1 = 1.0 - ((float)(ind % 12 - 0 * 4) / 4);
                    factor2 = (float)((int)(ind - 0) % 12) / 4;
                    Set_LED(j, 255 * factor1 + 0 * factor2, 0 * factor1 + 255 * factor2, 0 * factor1 + 0 * factor2);
                    WS2812_Send();
                    break;
                case 1: factor1 = 1.0 - ((float)(ind % 12 - 1 * 4) / 4);
                    factor2 = (float)((int)(ind - 4) % 12) / 4;
                    Set_LED(j, 0 * factor1 + 0 * factor2, 255 * factor1 + 0 * factor2, 0 * factor1 + 255 * factor2);
                    WS2812_Send();
                    break;
                case 2: factor1 = 1.0 - ((float)(ind % 12 - 2 * 4) / 4);
                    factor2 = (float)((int)(ind - 8) % 12) / 4;
                    Set_LED(j, 0 * factor1 + 255 * factor2, 0 * factor1 + 0 * factor2, 255 * factor1 + 0 * factor2);
                    WS2812_Send();
                    break;
            }
        }
        if(effStep >= 12) {effStep = 0; }
        else effStep++;
    }

    /**
     * @brief 自定义序列效果（预留）
     * @note 在此定义自定义颜色序列
     */
    void Sequence() {
        //define your color style here
    }

    /**
     * @brief 闪烁效果
     *
     * 按时间序列执行：全灭 -> 渐亮 -> 全亮 -> 渐灭 -> 全灭
     * effStep 范围 0~75.6，分4个阶段循环。
     */
    void Blink()
    {
        uint8_t e,r,g,b;
        if(effStep < 44) {
            // 阶段1：全灭，等待
            for(uint16_t j=0;j<MAX_LED;j++)
            {
                Set_LED(j, 0, 0, 0);
                WS2812_Send();
            }
        }
        else if(effStep  < 46) {
            // 阶段2：渐亮
            e = (effStep * 5) - 220;
            r = 255 * ( e / 10 ) + 0 * ( 1.0 - e / 10 );
            g = 255 * ( e / 10 ) + 0 * ( 1.0 - e / 10 );
            b = 255 * ( e / 10 ) + 0 * ( 1.0 - e / 10 );
            for(uint16_t j=0;j<12;j++)
                if((j%1)==0)
                {
                    Set_LED(j, r, g, b);
                    WS2812_Send();
                }
                else
                {
                    Set_LED(j, 0, 0, 0);
                    WS2812_Send();
                }
        }
        else if(effStep < 53.6) {
            // 阶段3：全亮，保持
            for(uint16_t j=0;j<MAX_LED;j++)
                if((j%1)==0)
                {
                    Set_LED(j, 255, 255, 255);
                    WS2812_Send();
                }
                else
                {
                    Set_LED(j, 0, 0, 0);
                    WS2812_Send();
                }
        }
        else if(effStep < 55.6) {
            // 阶段4：渐灭
            e = (effStep * 5) - 268;
            r = 0 * ( e / 10 ) + 255 * ( 1.0 - e / 10 );
            g = 0 * ( e / 10 ) + 255 * ( 1.0 - e / 10 );
            b = 0 * ( e / 10 ) + 255 * ( 1.0 - e / 10 );
            for(uint16_t j=0;j<MAX_LED;j++)
                if((j%1)==0)
                {
                    Set_LED(j, r, g, b);
                    WS2812_Send();
                }
                else
                {
                    Set_LED(j, 0, 0, 0);
                    WS2812_Send();
                }
        }
        else {
            // 其他：全灭
            for(uint16_t j=0;j<MAX_LED;j++)
            {
                Set_LED(j, 0, 0, 0);
                WS2812_Send();
            }
        }
        if(effStep >= 75.6) {effStep = 0; }
        else effStep++;
    }

    /**
     * @brief 呼吸灯渐变效果
     *
     * 所有LED同步从暗到亮再循环，effStep 范围 0~35.15。
     */
    void Fade() {
        uint8_t r,g,b;
        double e;
        e = (effStep * 20) / (double)703;
        r = ( e ) * 255 + 0 * ( 1.0 - e );
        g = ( e ) * 255 + 0 * ( 1.0 - e );
        b = ( e ) * 255 + 0 * ( 1.0 - e );
        for(uint16_t j=0;j<MAX_LED;j++) {
            if((j % 1) == 0)
            {
                Set_LED(j, r, g, b);
                WS2812_Send();
            }
            else
            {
                Set_LED(j, 0, 0, 0);
                WS2812_Send();
            }
        }
        if(effStep >= 35.15) {effStep = 0; }
        else effStep++;
    }

    /**
     * @brief 设置所有LED为纯色
     * @param color 预设颜色枚举值（ALLRed/ALLGreen/ALLBlue/ALLOff）
     */
    void PureColor(Rgb_style_t color) {
        uint8_t r,g,b;
        switch (color){
            case ALLRed:
                r = 100;
                g = 0;
                b = 0;
                break;
            case ALLBlue:
                r = 0;
                g = 0;
                b = 100;
                break;
            case ALLGreen:
                r = 0;
                g = 100;
                b = 0;
                break;
            case ALLOff:
                r = 0;
                g = 10;
                b = 0;
                break;
            default:
                break;
        }
        for(uint16_t j=0;j<MAX_LED;j++) {
            Set_LED(j, r, g, b);
            WS2812_Send();
        }
    }

};

#endif //REF_STM32F4_RGB_H

