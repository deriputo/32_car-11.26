#include "pid_app.h"
#include "bt_app.h"
#include "encoder_driver.h"
#include "motor_app.h"
#include "pid.h"
#include "tim_app.h"
#include "track_app.h"
#include "sys_app.h"
#include "motion_app.h"
#include "mission_app.h"
#include <math.h>

// 每次采样间隔为 20 ms。正常更新时，5 次采样覆盖约 100 ms。
#define SPEED_WINDOW_SIZE 5U
// 速度目标以脉冲/秒为单位，基础速度是左右轮目标的平均值。
#define CRUISE_SPEED_PPS 35.0f
#define MAX_TARGET_SPEED_PPS 100.0f
// 外环把偏线误差换成轮速修正量。比例项和微分项用于循迹，积分关闭。
#define STEERING_KP 9.0f
#define STEERING_KI 0.0f
#define STEERING_KD 7.0f
#define STEERING_SLOWDOWN_K 5.0f  // 每单位偏差减少的 pps，设 0 关闭
// 低电平表示黑线。从左到右依次为 light[0]（PB3）到 light[3]（PA12）。
#define LINE_ACTIVE_LEVEL 0U
#define LINE_SENSOR_ORDER_REVERSED 0U

float target_left = 0.0f;
float target_right = 0.0f;
// 内环输出范围是 0～90。目标为零时由电机驱动执行制动。
#define V_L_MAX 90
#define V_R_MAX 90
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
static float applied_boost;
static PID_T steering_pid;   // 循迹外环，输入偏线误差，输出左右轮速度修正量
static PID_T pid_speed_left;  // 左轮速度环 (内环)
static PID_T pid_speed_right; // 右轮速度环 (内环)

static bool read_line_error(BtControlSample *control)
{
    // 从左到右分配权重。只取检测到黑线的探头求平均。
    static const int8_t weights[4] = {-3, -1, 1, 3};
    int16_t sum = 0;

    light_read();
    for (uint8_t i = 0; i < 4; ++i) {
        if (light[i] == LINE_ACTIVE_LEVEL) {
            sum += weights[i];
            ++control->detected;
            control->sensors |= (uint8_t)(1U << i);
        }
    }

    // 全部离开黑线或全部压住黑线时，无法判断应该往哪边转。
    if (control->detected == 0U || control->detected == 4U) {
        return false;
    }

    // 例如中间两路压线时误差为 0，只有最右一路压线时误差为 +3。
    control->line_error = (float)sum / control->detected;
    if (LINE_SENSOR_ORDER_REVERSED) {
        control->line_error = -control->line_error;
    }
    return true;
}

static float update_wheel(PID_T *pid, float target, float speed)
{
    // 零目标制动，并清除该轮 PID 的历史状态。
    if (target <= 0.0f) {
        pid_reset(pid);
        return 0.0f;
    }

    // 重新驱动时预载积分 PWM，帮助刚解刹的车轮克服静摩擦。
    if (pid->integral == 0.0f && pid->out == 0.0f && pid->ki > 0.0f) {
        const float preload_pwm = fminf(pid->out_max, fminf(26.0f, 0.9f * target));
        pid->integral = preload_pwm / pid->ki;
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

void PID_ResetControllers(void)
{
    pid_reset(&steering_pid);
    pid_reset(&pid_speed_left);
    pid_reset(&pid_speed_right);
    applied_boost = 0.0f;
    target_left = 0.0f;
    target_right = 0.0f;
}

static float track_targets(const BtControlSample *control, bool line_valid, float cruise_pps, bool limit_turn)
{
    const float cruise = cruise_pps > 0.0f ? cruise_pps : CRUISE_SPEED_PPS;
    if (!line_valid) {
        // 全白防抖期间保留最近一次循迹目标。路段超时由任务状态机处理。
        if (control->detected == 4U) target_left = target_right = cruise;
        return 0.0f;
    }

    float turn = pid_calculate_positional(&steering_pid, -control->line_error);
    const float base = fmaxf(0.0f, cruise - STEERING_SLOWDOWN_K * fabsf(control->line_error));
    const float limit = fminf(base, MAX_TARGET_SPEED_PPS - base);
    turn = fminf(limit, fmaxf(-limit, turn));
    if (limit_turn) turn = fminf(6, fmaxf(-6, turn));
    target_left = base + turn;
    target_right = base - turn;
    return turn;
}

void PID_Task(void)
{
    // 主循环会反复调用，收到新的定时采样才更新一次控制输出。
    SpeedSample sample;
    if (BT_StopPending() || !timer_take_speed_sample(&sample)) {
        return;
    }

    // 两次累计计数相减得到本段脉冲数。无符号减法也能处理计数器回绕。
    const SpeedWindowEntry interval = {
        sample.sequence - previous_sample.sequence,
        sample.left_count - previous_sample.left_count,
        sample.right_count - previous_sample.right_count
    };
    speed_window[window_index] = interval;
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

    BtControlSample control = {0};
    control.periods = interval.periods;
    const bool line_valid = read_line_error(&control);
    // 全白防抖保留上一次的基础轮速和转向，先去掉只属于上一拍的增量。
    if (applied_boost > 0.0f) {
        target_left -= applied_boost;
        target_right -= applied_boost;
        applied_boost = 0.0f;
    }
    const SysMode mode = SYS_GetMode();
    bool speed_loop = false;
    MotionOutput motion = {0};
    // 按当前顶层模式分发控制权：
    //   1) AUTO1：交由赛道任务状态机决定循迹、盲跑原语或停车；
    //   2) IDLE + 测试动作：执行空地标定原语 (TEST,STR/ARC/TURN/SPIN)；
    //   3) RC 前进：走速度闭环（后退/原地转向在 sys_app.c 直接开环驱动）；
    //   4) 其他（IDLE 待命 / ESTOP 急停）：清空控制器保持制动。
    if (mode == SYS_MODE_AUTO1 && !BT_StopPending()) {
        uint8_t mask = control.sensors;
        if (LINE_SENSOR_ORDER_REVERSED) {
            mask = ((mask & 1U) << 3) | ((mask & 2U) << 1) |
                   ((mask & 4U) >> 1) | ((mask & 8U) >> 3);
        }
        const MissionSample input = {
            .left = sample.left_count, .right = sample.right_count,
            .periods = interval.periods,
            .wheel_pulses = interval.left_pulses != 0U || interval.right_pulses != 0U,
            .mask = mask, .line_error = control.line_error,
        };
        const MissionOutput output = MISSION_UpdateAuto1(&input);
        if (output.reset_steering) {
            pid_reset(&steering_pid);
            // 用捕线当拍的误差初始化微分项，保留轮速内环历史。
            steering_pid.last_error = control.line_error;
        }
        switch (output.drive) {
        case MISSION_TRACK:
            control.turn = track_targets(&control, line_valid, output.cruise_pps, output.limit_turn);
            if (output.boost_pps > 0.0f) {
                applied_boost = fminf(output.boost_pps, MAX_TARGET_SPEED_PPS - fmaxf(target_left, target_right));
                target_left += applied_boost;
                target_right += applied_boost;
            }
            speed_loop = true;
            break;
        case MISSION_WHEELS:
            motion = output.wheels;
            target_left = motion.direct_pwm ? 0.0f : motion.left;
            target_right = motion.direct_pwm ? 0.0f : motion.right;
            speed_loop = !motion.direct_pwm;
            break;
        case MISSION_BRAKE:
            PID_ResetControllers();
            motion.direct_pwm = true; // 本拍通过成对写入出口施加零驱动。
            break;
        }
    } else if (mode == SYS_MODE_IDLE && MOTION_IsActive() && !BT_StopPending()) {
        motion = MOTION_Update(sample.left_count, sample.right_count, control.sensors);
        if (!MOTION_IsActive()) {
            PID_ResetControllers();
            motion = (MotionOutput){.direct_pwm = true};
            const MotionResult result = MOTION_GetResult();
            BT_MotionStatus(result == MOTION_TIMEOUT ? "TIMEOUT" :
                            result == MOTION_LINE ? "LINE" :
                            result == MOTION_DONE ? "DONE" : "FAULT");
        } else if (!motion.direct_pwm) {
            target_left = motion.left;
            target_right = motion.right;
            speed_loop = true;
        }
    } else if (mode == SYS_MODE_RC && SYS_ForwardTarget() > 0.0f) {
        target_left = target_right = SYS_ForwardTarget();
        speed_loop = true;
    } else {
        PID_ResetControllers();
        motion.direct_pwm = mode != SYS_MODE_RC; // 遥控开环输出由 SYS_Task 管理。
    }

    // 内环比较每个轮子的目标和实测速度，分别给左右电机输出驱动指令。
    control.left = (BtWheelSample){
        target_left, left_pulses * pulses_to_pps, 0.0f, V_L_MAX, interval.left_pulses
    };
    control.right = (BtWheelSample){
        target_right, right_pulses * pulses_to_pps, 0.0f, V_R_MAX, interval.right_pulses
    };
    // 最终执行出口：全部通过 BT_ApplyDrive() 加串口级锁成对写入左右电机，防止被中断急停交错覆盖
    if (motion.direct_pwm) {
        if (BT_ApplyDrive(motion.left, motion.right)) {
            control.left.pwm = fabsf(motion.left);
            control.right.pwm = fabsf(motion.right);
        }
    } else if (speed_loop) {
        control.left.pwm = update_wheel(&pid_speed_left, control.left.target, control.left.speed);
        control.right.pwm = update_wheel(&pid_speed_right, control.right.target, control.right.speed);
        (void)BT_ApplyDrive(control.left.pwm, control.right.pwm);
    } else {
        // RC 直接驱动电机，仍可读取轮速并记录 PWM 幅值。
        SYS_GetManualPwm(&control.left.pwm, &control.right.pwm);
        control.left.pwm = fabsf(control.left.pwm);
        control.right.pwm = fabsf(control.right.pwm);
    }

    // PWM 写完后才处理诊断和入队，队列拥塞时不会等待串口。
    if (!BT_StopPending()) {
        BT_ReportControl(&control);
    }
}
