#ifndef FLOAT_UTILS_H
#define FLOAT_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 从字符串中解析浮点数（跳过命令字符和空格）
 * @param str 输入字符串（格式: "cmd value"）
 * @return 解析得到的浮点数，解析失败返回 0
 */
float parseNumber(const char* str);

/**
 * @brief 使用整型模拟浮点数输出（避免嵌入式printf不支持浮点数）
 * @param value 要输出的浮点数
 */
void printFloat(float value);

#ifdef __cplusplus
}
#endif

#endif /* FLOAT_UTILS_H */