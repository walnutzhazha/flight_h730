#ifndef __App_freeRTOS_task_H__
#define __App_freeRTOS_task_H__

#include "freeRTOS.h"
#include "task.h"
#include "Com_debug.h"
#include "Int_led.h"
#include "Int_tp4336.h"
#include "Int_motor.h"
#include "Com_config.h"
#include "Int_SI24R1.h"
#include "App_receive_data.h"
#include "App_flight.h"

void App_freeRTOS_task_start(void);


#endif
