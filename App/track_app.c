#include "track_app.h"

uint8_t light[4];

/**
 * @brief 读取传感器原始值(保留原有接口)
 */
void light_read(void)
{
    light[0] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    light[1] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);
    light[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);
    light[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12);
  
    // 调试输出(可选,取消注释以启用)
    // my_printf(&huart1,"light:%d,%d,%d,%d\r\n",light[0],light[1],light[2],light[3]);
}



