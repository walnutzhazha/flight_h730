#ifndef __COM_DEBUG_H__
#define __COM_DEBUG_H__

#include "usart.h"
#include "stdio.h"
#include "stdarg.h"
#include "string.h"


#define DEBUG_LOG_ENABLE 1

#ifdef DEBUG_LOG_ENABLE

/*AC6不需要截取，自带截取文件名功能*/
//strrchr()函数用于查找字符串中最后一次出现指定字符的位置，并返回该位置的指针。如果指定字符在字符串中不存在，则返回NULL。该函数的原型如下：
//#define __FILE_NAME (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)
//#define __FILE_NAME__ (strrchr(__FILE_NAME, '\\') ? strrchr(__FILE_NAME, '\\') + 1 : __FILE_NAME)

#define debug_printf(format, ...) printf("[%s:%d] " format, __FILE__, __LINE__, ##__VA_ARGS__)

#else

#define debug_printf(format, ...)


#endif

#endif
