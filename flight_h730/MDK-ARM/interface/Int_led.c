#include "Int_led.h"

void Int_led_On(LED_Struct *led)
{
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_RESET);
}

void Int_led_Off(LED_Struct *led)
{
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_SET);
}

void Int_led_Toggle(LED_Struct *led)
{
    HAL_GPIO_TogglePin(led->port, led->pin);
}
