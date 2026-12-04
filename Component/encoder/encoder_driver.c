#include "encoder_driver.h"

uint8_t left_count = 0;
uint8_t right_count = 0;
uint8_t left_speed = 0;
uint8_t right_speed = 0;

// 速度滤波变量
#define SPEED_BUFFER_SIZE 5

/**
 * @brief 计算带滤波的速度值
 * @param wheel_id 轮子标识: 0-左轮, 1-右轮
 * @param count 当前周期内的脉冲计数（会被清零）
 * @return 滤波后的速度值
 */
uint8_t calculate_speed_with_filter(uint8_t wheel_id, uint8_t *count)
{
    // 为左右轮分别维护独立的静态变量
    static uint8_t left_speed_buffer[SPEED_BUFFER_SIZE] = {0};
    static uint8_t right_speed_buffer[SPEED_BUFFER_SIZE] = {0};
    static uint8_t left_buffer_index = 0;
    static uint8_t right_buffer_index = 0;

    uint8_t *speed_buffer;
    uint8_t *buffer_index;

    // 根据轮子ID选择对应的缓冲区
    if (wheel_id == 0) {
        speed_buffer = left_speed_buffer;
        buffer_index = &left_buffer_index;
    } else {
        speed_buffer = right_speed_buffer;
        buffer_index = &right_buffer_index;
    }

    // 更新速度缓冲区（滑动平均滤波）
    speed_buffer[*buffer_index] = (*count) * 50;
    *buffer_index = (*buffer_index + 1) % SPEED_BUFFER_SIZE;

    // 计算平均速度
    uint16_t sum = 0;
    for(uint8_t i = 0; i < SPEED_BUFFER_SIZE; i++)
    {
        sum += speed_buffer[i];
    }

    // 清零计数器
    *count = 0;

    return sum / SPEED_BUFFER_SIZE;
}

/**
 * @brief 外部中断回调函数
 * @param GPIO_Pin 触发中断的引脚
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // 左轮码盘中断
    if (GPIO_Pin == GPIO_PIN_11)
    {
        left_count++;
    }
    // 右轮码盘中断
    if (GPIO_Pin == GPIO_PIN_10)
    {
        right_count++;
    }
}





