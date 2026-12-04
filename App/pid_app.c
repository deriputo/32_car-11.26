#include "pid_app.h"

float target_left = 0.0f;
float target_right = 0.0f;
#define V_L_MAX 70  // 修改此值可以改变最大PWM
#define V_R_MAX 70
#define V_L_MIN 0  // 修改此值可以改变最小PWM(如果想要倒转自己设置为负数，默认不倒转)
#define V_R_MIN 0

/* PID 控制器实例 */
static PID_T pid_speed_left;  // 左轮速度环 (内环)
static PID_T pid_speed_right; // 右轮速度环 (内环)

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

static float update_wheel(PID_T *pid, float target, float speed)
{
    if (target <= 0.0f) {
        pid_reset(pid);
        return 0.0f;
    }

    pid_set_target(pid, target);
    return pid_calculate_positional(pid, speed);
}

void PID_Task(float left_speed, float right_speed)
{
    motor_set_l(update_wheel(&pid_speed_left, target_left, left_speed));
    motor_set_r(update_wheel(&pid_speed_right, target_right, right_speed));
}
