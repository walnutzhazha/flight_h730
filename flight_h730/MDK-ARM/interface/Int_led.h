#ifndef __INT_LED_H__
#define __INT_LED_H__
#include "main.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} LED_Struct;

void Int_led_On(LED_Struct *led);
void Int_led_Off(LED_Struct *led);
void Int_led_Toggle(LED_Struct *led);

#endif
