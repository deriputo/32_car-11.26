#include "pid_app.h"
#include "encoder_driver.h"
#include "motor_app.h"
#include "pid.h"
#include "tim_app.h"
#include "track_app.h"
#include <math.h>

// 每次采样间隔为 20 ms。正常更新时，5 次采样覆盖约 100 ms。
#define SPEED_WINDOW_SIZE 5U
// 速度目标以脉冲/秒为单位，基础速度是左右轮目标的平均值。
#define CRUISE_SPEED_PPS 50.0f
#define MAX_TARGET_SPEED_PPS 100.0f
// 外环把偏线误差换成轮速修正量。初始只用比例项，积分和微分为零。
#define STEERING_KP 12.0f
#define STEERING_KI 0.0f
#define STEERING_KD 0.0f
// 例程约定低电平表示黑线，light[0] 在最左。接线镜像时可反转误差方向。
#define LINE_ACTIVE_LEVEL 0U
#define LINE_SENSOR_ORDER_REVERSED 0U

float target_left = 0.0f;
float target_right = 0.0f;
// 内环输出范围是 0～70。目标为零时由电机驱动执行制动。
#define V_L_MAX 70
#define V_R_MAX 70
#define V_L_MIN 0
#define V_R_MIN 0

typedef struct {
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
} PidParams_t;

static const PidParams_t pid_params_left = {
    .kp = 0.69,
    .ki = 0.11,
    .kd = 0.2,
    .out_min = V_L_MIN,
    .out_max = V_L_MAX,
};

static const PidParams_t pid_params_right = {
    .kp = 0.69,
    .ki = 0.11,
    .kd = 0.2,
    .out_min = V_R_MIN,
    .out_max = V_R_MAX,
};

typedef struct {
    uint32_t periods;
    uint32_t left_pulses;
    uint32_t right_pulses;
} SpeedWindowEntry;

static SpeedSample previous_sample;
static SpeedWindowEntry speed_window[SPEED_WINDOW_SIZE];
static uint8_t window_index;
static PID_T steering_pid;   // 循迹外环，输入偏线误差，输出左右轮速度修正量
static PID_T pid_speed_left;  // 左轮速度环 (内环)
static PID_T pid_speed_right; // 右轮速度环 (内环)

static bool read_line_error(float *error)
{
    // 从左到右分配权重。只取检测到黑线的探头求平均。
    static const int8_t weights[4] = {-3, -1, 1, 3};
    int16_t sum = 0;
    uint8_t detected = 0;

    light_read();
    for (uint8_t i = 0; i < 4; ++i) {
        if (light[i] == LINE_ACTIVE_LEVEL) {
            sum += weights[i];
            ++detected;
        }
    }

    // 全部离开黑线或全部压住黑线时，无法判断应该往哪边转。
    if (detected == 0U || detected == 4U) {
        return false;
    }

    // 例如中间两路压线时误差为 0，只有最右一路压线时误差为 +3。
    *error = (float)sum / detected;
    if (LINE_SENSOR_ORDER_REVERSED) {
        *error = -*error;
    }
    return true;
}

static float update_wheel(PID_T *pid, float target, float speed)
{
    // 停车时清除该轮 PID 的历史误差，恢复行驶时从零开始计算。
    if (target <= 0.0f) {
        pid_reset(pid);
        return 0.0f;
    }

    pid_set_target(pid, target);
    return pid_calculate_positional(pid, speed);
}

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

    // 差速限幅后，两轮目标都在 0 到最高目标速度之间。
    const float steering_limit =
        fminf(CRUISE_SPEED_PPS, MAX_TARGET_SPEED_PPS - CRUISE_SPEED_PPS);

    // 把开机时的累计计数作为起点，第一窗只统计之后的脉冲。
    Encoder_ReadCounts(&previous_sample.left_count, &previous_sample.right_count);
    pid_init(&steering_pid, STEERING_KP, STEERING_KI, STEERING_KD,
             0.0f, -steering_limit, steering_limit);
}

void PID_Task(void)
{
    // 主循环会反复调用，收到新的定时采样才更新一次控制输出。
    SpeedSample sample;
    if (!timer_take_speed_sample(&sample)) {
        return;
    }

    // 两次累计计数相减得到本段脉冲数。无符号减法也能处理计数器回绕。
    speed_window[window_index] = (SpeedWindowEntry){
        sample.sequence - previous_sample.sequence,
        sample.left_count - previous_sample.left_count,
        sample.right_count - previous_sample.right_count
    };
    previous_sample = sample;
    window_index = (window_index + 1U) % SPEED_WINDOW_SIZE;

    // 用窗口内的总脉冲除以总时长。主循环晚取样时，中间的计数仍会纳入计算。
    uint32_t total_periods = 0;
    uint32_t left_pulses = 0;
    uint32_t right_pulses = 0;
    for (uint8_t i = 0; i < SPEED_WINDOW_SIZE; ++i) {
        total_periods += speed_window[i].periods;
        left_pulses += speed_window[i].left_pulses;
        right_pulses += speed_window[i].right_pulses;
    }
    // 例如 20 ms 内得到 6 个脉冲，换算后等于 300 脉冲/秒。
    const float pulses_to_pps = (1000.0f / SPEED_SAMPLE_PERIOD_MS) / total_periods;

    float line_error;
    if (read_line_error(&line_error)) {
        // 外环目标是居中。黑线偏右时修正量为正，让左轮加速、右轮减速。
        const float turn = pid_calculate_positional(&steering_pid, -line_error);
        target_left = CRUISE_SPEED_PPS + turn;
        target_right = CRUISE_SPEED_PPS - turn;
    } else {
        // 无法判断方向时将两轮目标设为零，等再次检测到有效黑线。
        pid_reset(&steering_pid);
        target_left = 0.0f;
        target_right = 0.0f;
    }

    // 内环比较每个轮子的目标和实测速度，分别给左右电机输出驱动指令。
    motor_set_l(update_wheel(&pid_speed_left, target_left, left_pulses * pulses_to_pps));
    motor_set_r(update_wheel(&pid_speed_right, target_right, right_pulses * pulses_to_pps));
}
