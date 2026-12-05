#ifndef FIXTURE_MAIN_H
#define FIXTURE_MAIN_H
#include <stdint.h>
typedef struct { uint32_t BSRR; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
extern GPIO_TypeDef fake_gpio;
#define GPIOC (&fake_gpio)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_NOPULL 0
#define GPIO_SPEED_FREQ_LOW 2
#define __HAL_RCC_GPIOC_CLK_ENABLE() fixture_gpio_clock()
void fixture_gpio_clock(void);
void HAL_GPIO_Init(GPIO_TypeDef *, const GPIO_InitTypeDef *);
uint32_t HAL_GetTick(void);
#endif
