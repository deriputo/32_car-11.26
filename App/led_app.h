#ifndef LED_APP_H
#define LED_APP_H

#include <stdbool.h>

#ifndef TURN_LED_ACTIVE_LEVEL
#define TURN_LED_ACTIVE_LEVEL GPIO_PIN_RESET
#endif

#ifndef TURN_LED_SWAP_LR
#define TURN_LED_SWAP_LR 0U
#endif

typedef enum {
    LED_OFF = 0,
    LED_BOTH_ON,
    LED_LINK_LOST,
    LED_TURN_LEFT,
    LED_TURN_RIGHT,
    LED_FINISH,
    LED_TASK_LEFT_FIRST,
    LED_TASK_RIGHT_FIRST,
    LED_PATTERN_COUNT
} LedPattern;

void LED_Init(void);
void LED_SetPattern(LedPattern pattern);
bool LED_IsBusy(void);
// 有限闪灯自然结束后置位。设置任何新模式时清除。
bool LED_IsComplete(void);
void LED_Task(void);

#endif
