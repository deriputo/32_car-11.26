#include "tim_app.h"

uint32_t measure_timer20ms = 0;

void timer_init(void)
{
  HAL_TIM_Base_Start_IT(&htim2);
}

/**
 * @brief 中断回调
 * @param None
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  // TIM2 中断服务程序（1ms 中断）
  if(htim->Instance == htim2.Instance)
  {
      if(++measure_timer20ms % 20 == 0)  // 20ms读取一次（50Hz）
      {
        // 计算速度：脉冲数 * 50 (1秒/20ms)
        left_speed = calculate_speed_with_filter(0, &left_count);
        right_speed = calculate_speed_with_filter(1, &right_count);
        
//        target_left = 20;   //仅为测试使用
//        target_right = 40;  //仅为测试使用
//        my_printf(&huart1,"speed:%d,%d\r\n",left_speed,right_speed); //仅为测试使用
//        motor_set_l(40);  //仅为测试使用
//        motor_set_r(30); //仅为测试使用
		  light_read(); // 光电管读取
        PID_Task(); // 电机pid
      }
    }
}


