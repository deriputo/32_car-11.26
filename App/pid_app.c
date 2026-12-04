#include "pid_app.h"
#include "encoder_driver.h"
#include "motor_app.h"
#include "pid.h"
#include "tim_app.h"
#include "track_app.h"
#include <math.h>

#define SPEED_WINDOW_SIZE 5U
#define CRUISE_SPEED_PPS 50.0f
#define MAX_TARGET_SPEED_PPS 100.0f
#define STEERING_KP 12.0f
#define STEERING_KI 0.0f
#define STEERING_KD 0.0f
#define LINE_ACTIVE_LEVEL 0U
#define LINE_SENSOR_ORDER_REVERSED 0U

float target_left = 0.0f;
float target_right = 0.0f;
#define V_L_MAX 70  // 修改此值可以改变最大PWM
#define V_R_MAX 70
#define V_L_MIN 0  // 修改此值可以改变最小PWM(如果想要倒转自己设置为负数，默认不倒转)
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
static PID_T steering_pid;
static PID_T pid_speed_left;  // 左轮速度环 (内环)
static PID_T pid_speed_right; // 右轮速度环 (内环)

static bool read_line_error(float *error)
{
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

    // Neither a blank track nor a fully covered array gives a steering direction.
    if (detected == 0U || detected == 4U) {
        return false;
    }

    *error = (float)sum / detected;
    if (LINE_SENSOR_ORDER_REVERSED) {
        *error = -*error;
    }
    return true;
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

    const float steering_limit =
        fminf(CRUISE_SPEED_PPS, MAX_TARGET_SPEED_PPS - CRUISE_SPEED_PPS);

    Encoder_ReadCounts(&previous_sample.left_count, &previous_sample.right_count);
    pid_init(&steering_pid, STEERING_KP, STEERING_KI, STEERING_KD,
             0.0f, -steering_limit, steering_limit);
}

void PID_Task(void)
{
    SpeedSample sample;
    if (!timer_take_speed_sample(&sample)) {
        return;
    }

    // Unsigned subtraction also handles counter rollover.
    speed_window[window_index] = (SpeedWindowEntry){
        sample.sequence - previous_sample.sequence,
        sample.left_count - previous_sample.left_count,
        sample.right_count - previous_sample.right_count
    };
    previous_sample = sample;
    window_index = (window_index + 1U) % SPEED_WINDOW_SIZE;

    uint32_t total_periods = 0;
    uint32_t left_pulses = 0;
    uint32_t right_pulses = 0;
    for (uint8_t i = 0; i < SPEED_WINDOW_SIZE; ++i) {
        total_periods += speed_window[i].periods;
        left_pulses += speed_window[i].left_pulses;
        right_pulses += speed_window[i].right_pulses;
    }
    const float pulses_to_pps = (1000.0f / SPEED_SAMPLE_PERIOD_MS) / total_periods;

    float line_error;
    if (read_line_error(&line_error)) {
        // The PID target is zero; negate the measurement for a right-positive correction.
        const float turn = pid_calculate_positional(&steering_pid, -line_error);
        target_left = CRUISE_SPEED_PPS + turn;
        target_right = CRUISE_SPEED_PPS - turn;
    } else {
        pid_reset(&steering_pid);
        target_left = 0.0f;
        target_right = 0.0f;
    }

    motor_set_l(update_wheel(&pid_speed_left, target_left, left_pulses * pulses_to_pps));
    motor_set_r(update_wheel(&pid_speed_right, target_right, right_pulses * pulses_to_pps));
}
