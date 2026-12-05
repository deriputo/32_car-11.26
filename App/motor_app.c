#include "motor_app.h"
#include "tim.h"

static Motor_t left_motor;
static Motor_t right_motor;

void Motor_Init(void)
{
    // 外接 TB6612FNG 左路：PA6 (TIM3_CH1) 输出 PWM，PA2/PA3 控制方向。
    Motor_Create(&left_motor, &htim3, TIM_CHANNEL_1,
                 GPIOA, GPIO_PIN_2, GPIOA, GPIO_PIN_3, 0U);

    // 右路：PA7 (TIM3_CH2) 输出 PWM，PA4/PA5 控制方向。右轮反装。
    Motor_Create(&right_motor, &htim3, TIM_CHANNEL_2,
                 GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_5, 1U);
}

// speed 是驱动指令，范围为 -100.0 到 +100.0，支持一位小数。
void motor_set_l(float speed)
{
    Motor_SetSpeed(&left_motor, speed);
}

void motor_set_r(float speed)
{
    Motor_SetSpeed(&right_motor, speed);
}

void motor_break(void)
{
    Motor_Stop(&right_motor);
    Motor_Stop(&left_motor);
}
