/**
 * @file rgb.cpp
 * @brief RGB LED灯带驱动实现
 */

#include "rgb.hpp"

/**
 * @brief RGB构造函数
 * @param m 初始化模式（预留，暂未使用）
 */
RGB::RGB(uint8_t m) {
    //init here
}

/**
 * @brief 运行指定的灯光效果
 * @param mode 灯光效果样式枚举值
 */
void RGB::Run(RGB::Rgb_style_t mode) {
    switch (mode) {
        case RAINBOW: {
            RainBow();
            break;
        }
        case FADE:{
            Fade();
            break;
        }
        case BLINK:{
            Blink();
            break;
        }
        case ALLRed:{
            PureColor(ALLRed);
            break;
        }
        case ALLGreen:{
            PureColor(ALLGreen);
            break;
        }
        case ALLBlue:{
            PureColor(ALLBlue);
            break;
        }
        default:
            break;
    }
}

/**
 * @brief DMA发送完成中断回调
 * @param flag 中断标志
 */
void RGB::Interrupt(uint8_t flag) {
    data_sentflag = flag;
}


