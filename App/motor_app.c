#include "motor_app.h"

Motor_t right_motor;
Motor_t left_motor; 

// 给两台电机分配 PWM 通道和方向引脚。
void Motor_Init(void)
{
    // 左电机配置
    Motor_Create(&left_motor, &htim1,
                 TIM_CHANNEL_4,                          // PWM通道
                 GPIOB, GPIO_PIN_12,                      // IN1 GPIO
                 GPIOB, GPIO_PIN_13,                     // IN2 GPIO
                 0);                                     // 左电机方向保持原样

    // 右电机配置
    Motor_Create(&right_motor, &htim1,
                 TIM_CHANNEL_1,                          // PWM通道
                 GPIOB, GPIO_PIN_14,                     // IN1 GPIO
                 GPIOB, GPIO_PIN_15,                     // IN2 GPIO
                 1);                                     // 右电机方向取反，使同号指令可以驱动车轮同向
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
