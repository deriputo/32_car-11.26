#include "motor_app.h"

Motor_t right_motor;
Motor_t left_motor; 

void Motor_Init(void)
{
    // 左电机配置
    Motor_Create(&left_motor, &htim1,
                 TIM_CHANNEL_4,                          // PWM通道
                 GPIOB, GPIO_PIN_12,                      // IN1 GPIO
                 GPIOB, GPIO_PIN_13,                     // IN2 GPIO
                 0);                                     // 正装/反装

    // 右电机配置
    Motor_Create(&right_motor, &htim1,
                 TIM_CHANNEL_1,                          // PWM通道
                 GPIOB, GPIO_PIN_14,                     // IN1 GPIO
                 GPIOB, GPIO_PIN_15,                     // IN2 GPIO
                 1);                                     // 正装/反装
}

//speed -100.0 ~ +100.0, 支持一位小数精度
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
