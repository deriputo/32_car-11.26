#include "pid_app.h"

uint8_t target_left = 10;
uint8_t target_right = 0;
#define V_L_MAX 70  // 修改此值可以改变最大PWM
#define V_R_MAX 70
#define V_L_MIN 0  // 修改此值可以改变最小PWM(如果想要倒转自己设置为负数，默认不倒转)
#define V_R_MIN 0

/* PID 控制器实例 */
PID_T pid_speed_left;  // 左轮速度环 (内环)
PID_T pid_speed_right; // 右轮速度环 (内环)

/**************************************************************************************************
 * @brief PID 参数配置
 **************************************************************************************************/
// 左轮速度环 (内环) PI 参数
PidParams_t pid_params_left = {
    .kp = 0.69,
    .ki = 0.11,
    .kd = 0.2,
    .out_min = V_L_MIN,
    .out_max = V_L_MAX,
};

// 右轮速度环 (内环) PI 参数
PidParams_t pid_params_right = {
    .kp = 0.69,
    .ki = 0.11,
    .kd = 0.2,
    .out_min = V_R_MIN,
    .out_max = V_R_MAX,
};

/**
 * @brief 初始化所有PID控制器
 * @param None
 * @retval None
 */
void PID_Init(void)
{
    // 初始化左轮速度环
    pid_init(&pid_speed_left,
             pid_params_left.kp, pid_params_left.ki, pid_params_left.kd,
             0.0f, pid_params_left.out_min, pid_params_left.out_max);

    // 初始化右轮速度环
    pid_init(&pid_speed_right,
             pid_params_right.kp, pid_params_right.ki, pid_params_right.kd,
             0.0f, pid_params_right.out_min, pid_params_right.out_max);

}

/**
 * @brief PID 控制函数，由系统响应任务10ms周期调用：每10ms调用
 * @param None
 * @retval None
 */
void PID_Task(void)
{
    pid_set_target(&pid_speed_left,target_left);
    pid_set_target(&pid_speed_right,target_right);
    float left_pwm = pid_calculate_positional(&pid_speed_left, left_speed);
    float right_pwm = pid_calculate_positional(&pid_speed_right, right_speed);

    // 可选：串口打印信息
//  my_printf(&huart1,"left&&right:%d,%d,%d,%d\r\n", target_left,left_speed,target_right,right_speed);
//  my_printf(&huart1,"right:%d,%d\r\n", target_right,right_speed);
    
    // 用于快速刹车
    if(target_left == 0)
      left_pwm = 0;
    if(target_right == 0)
      right_pwm = 0;
    
    // 设置pwm
    motor_set_l(left_pwm);
    motor_set_r(right_pwm);
}
