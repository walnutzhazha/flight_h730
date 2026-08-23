#ifndef __APP_FREERTOS_TASK_H__
#define __APP_FREERTOS_TASK_H__

#include "FreeRTOS.h"
#include "task.h"
#include "Com_debug.h"
#include "Int_tp4336.h"
#include "Int_SI24R1.h"
#include "App_process_data.h"
#include "App_transmit_data.h"



void App_freeRTOS_task_start(void);

#endif /* __APP_FREERTOS_TASK_H__ */
