#ifndef LED_APP_H
#define LED_APP_H

#include <stdbool.h>

/* 左右转向灯硬件极性与左右对调宏（对应原理图 PC14/LED9 与 PC15/LED10） */
#ifndef TURN_LED_ACTIVE_LEVEL
#define TURN_LED_ACTIVE_LEVEL GPIO_PIN_SET    // 实车高电平点亮，低电平熄灭
#endif

#ifndef TURN_LED_SWAP_LR
#define TURN_LED_SWAP_LR 0U  // 0: PC14=左灯, PC15=右灯；1: 左右互换
#endif

/* 赛题规定的 8 种非阻塞灯光模式（由 HAL_GetTick 驱动，绝不阻塞急停） */
typedef enum {
    LED_OFF = 0,          // 双灯熄灭（普通自主行驶态 / 待命）
    LED_BOTH_ON,          // 双灯常亮（蓝牙遥控正常连接态）
    LED_LINK_LOST,        // 双灯 200ms 亮/灭同步快闪（遥控断连或 400ms 超时告警）
    LED_TURN_LEFT,        // 左灯 500ms 亮/灭两次，右灯灭（左直角弯）
    LED_TURN_RIGHT,       // 右灯 500ms 亮/灭两次，左灯灭（右直角弯）
    LED_FINISH,           // 双灯 500ms 同步亮/灭两次（终点掉头停稳后）
    LED_TASK_LEFT_FIRST,  // 先左灯闪两次，再右灯闪两次（A 框确认：1 条横条，先左后右）
    LED_TASK_RIGHT_FIRST, // 先右灯闪两次，再左灯闪两次（A 框确认：2 条横条，先右后左）
    LED_PATTERN_COUNT
} LedPattern;

void LED_Init(void);
void LED_SetPattern(LedPattern pattern);
bool LED_IsBusy(void);
// 有限次闪灯（编号 3~7）自然播放完毕后置位 true；切换任何新模式时自动清零。
bool LED_IsComplete(void);
void LED_Task(void);

#endif
