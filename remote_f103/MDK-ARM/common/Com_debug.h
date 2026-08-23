#ifndef __Com_debug_H__
#define __Com_debug_H__


#include "usart.h"
#include "stdio.h"


#define DEBUG_ENABLE    1
#ifdef DEBUG_ENABLE

#define debug_printf(format, ...) printf("[%s:%d] " format, __FILE_NAME__, __LINE__, ##__VA_ARGS__)

#else
#define debug_printf(format, ...) (void)0

#endif

#endif
