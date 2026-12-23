#include "float_utils.h"
#include <stdio.h>
#include <stdlib.h>

float parseNumber(const char* str) {
    const char* p = str;
    // 找到第一个空格或制表符
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        p++;
    }
    // 跳过空格
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    // 使用 atof 解析
    return atof(p);
}

void printFloat(float value) {
    int intPart = (int)value;
    int decPart = (int)((value - intPart) * 100);
    if (decPart < 0) decPart = -decPart;
    printf("%d.%02d", intPart, decPart);
}