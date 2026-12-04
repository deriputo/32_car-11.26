#include "encoder_driver.h"
#include "main.h"

// 中断负责累加，采样时只读取，计数器无需清零。
static volatile uint32_t left_count;
static volatile uint32_t right_count;

void Encoder_ReadCounts(uint32_t *left, uint32_t *right)
{
    *left = left_count;
    *right = right_count;
}

// 每个格栅下降沿计一次。PB11 接左轮，PB10 接右轮。
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_11) {
        ++left_count;
    } else if (GPIO_Pin == GPIO_PIN_10) {
        ++right_count;
    }
}
