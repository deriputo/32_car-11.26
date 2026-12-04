#include "encoder_driver.h"
#include "main.h"

static volatile uint32_t left_count;
static volatile uint32_t right_count;

void Encoder_ReadCounts(uint32_t *left, uint32_t *right)
{
    *left = left_count;
    *right = right_count;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_11) {
        ++left_count;
    } else if (GPIO_Pin == GPIO_PIN_10) {
        ++right_count;
    }
}
