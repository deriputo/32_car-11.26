#include "motion_app.h"
#include "main.h"
#include "motor_app.h"
#include <math.h>

typedef enum { STRAIGHT, ARC, PIVOT, SPIN } Action;
static struct {
    Action action;
    MotionResult result;
    bool right, capture, first;
    float speed, goal, blind, ratio, best_progress;
    uint32_t start_ms, last_ms, start_l, start_r;
} move;

static float angle_pulses(float degrees)
{
    return degrees * 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM;
}

static bool begin(Action action, bool right, float speed, float goal, bool capture, float blind)
{
    if (MOTION_IsActive() || !(speed > 0 && speed <= MOTION_MAX_PPS) ||
        !isfinite(goal) || !isfinite(blind) || goal < 0 || blind < 0) return false;
    move.action = action;
    move.right = right;
    move.speed = speed;
    move.goal = goal;
    move.capture = capture;
    move.blind = blind;
    move.first = true;
    move.start_ms = HAL_GetTick();
    move.result = MOTION_RUNNING;
    return true;
}

bool MOTION_StartStraight(float speed, uint32_t goal, bool capture, uint32_t blind)
{
    return begin(STRAIGHT, false, speed, goal, capture, blind);
}

bool MOTION_StartArc(bool right, float radius, float degrees, float speed, bool capture, float blind)
{
    float half = WHEEL_TRACK_CM * 0.5f;
    if (!isfinite(radius) || !(radius > half && degrees > 0) ||
        !begin(ARC, right, speed, angle_pulses(degrees), capture, angle_pulses(blind))) return false;
    move.ratio = (radius - half) / (radius + half);
    return true;
}

bool MOTION_StartTurn(bool right, float degrees, bool spin, bool capture, float blind)
{
    return degrees > 0 && begin(spin ? SPIN : PIVOT, right, MOTION_PIVOT_PPS,
                                angle_pulses(degrees), capture, angle_pulses(blind));
}

bool MOTION_IsActive(void) { return move.result == MOTION_RUNNING; }
MotionResult MOTION_GetResult(void) { return move.result; }

void MOTION_Abort(void)
{
    if (MOTION_IsActive()) {
        move.result = MOTION_ABORTED;
        motor_break();
    }
}

static bool encoder_path_valid(float outer, float inner)
{
    // 原地掉头和直线都需要两轮参与。极短的原语容许编码器量化误差。
    if (move.action == SPIN || move.action == STRAIGHT) {
        return outer + inner < 6.0f || (outer > 0.0f && inner > 0.0f);
    }
    if (move.action == ARC) {
        // 角度仍按脉冲差计算，但方向相反或内轮明显应走而未走时判故障。
        return outer >= inner && (inner > 0.0f || move.ratio * outer < 3.0f);
    }
    return true;
}

static float bounded(float speed)
{
    return fminf(MOTION_MAX_PPS, fmaxf(0, speed));
}

MotionOutput MOTION_Update(uint32_t left, uint32_t right, uint8_t mask)
{
    MotionOutput out = {0};
    if (!MOTION_IsActive()) return out;
    uint32_t now = HAL_GetTick();
    // 第一次真正输出驱动时才建立起点，避免消费指令之前的旧快照。
    if (move.first) {
        move.start_l = left;
        move.start_r = right;
        move.last_ms = now;
        move.best_progress = 0.0f;
        move.first = false;
    }
    float dl = (uint32_t)(left - move.start_l);
    float dr = (uint32_t)(right - move.start_r);
    float outer = move.right ? dl : dr;
    float inner = move.right ? dr : dl;
    float progress, vout = move.speed, vin = 0;
    bool line = mask != 0;
    bool reverse_fault = false;
    if (move.action == STRAIGHT) {
        progress = (dl + dr) * 0.5f;
        float correction = MOTION_SYNC_K * (dl - dr);
        out.left = bounded(move.speed - correction);
        out.right = bounded(move.speed + correction);
    } else {
        if (move.action == ARC) {
            // 内轮先行时保持零进度，明显反向则制动。
            progress = outer > inner ? outer - inner : 0.0f;
            reverse_fault = inner - outer >= 6.0f;
            float correction = MOTION_SYNC_K * (inner - move.ratio * outer);
            vin = bounded(move.ratio * move.speed - correction);
            vout = bounded(move.speed + correction);
        } else {
            line = (mask & 6U) && mask != 15U;
            // 单轮转弯只看外轮；原地反转仍产生正计数，因此必须求和。
            progress = outer;
            if (move.action == SPIN) {
                progress = outer + inner;
                vin = -SPIN_PWM;
                vout = SPIN_PWM;
                out.direct_pwm = true;
            }
        }
        out.left = move.right ? vout : vin;
        out.right = move.right ? vin : vout;
    }
    const bool reached_limit = move.goal > 0.0f && progress >= move.goal;
    const bool caught = move.capture && line && progress >= move.blind &&
                        (move.goal == 0.0f || progress <= ceilf(move.goal) + 2.0f);
    if (now - move.start_ms >= MOTION_TIMEOUT_MS || now - move.last_ms >= MOTION_STALL_MS) {
        move.result = MOTION_TIMEOUT;
    } else if (reverse_fault) {
        move.result = MOTION_FAULT;
    } else if (caught || reached_limit) {
        move.result = !encoder_path_valid(outer, inner) ? MOTION_FAULT :
                      caught ? MOTION_LINE : MOTION_DONE;
    } else if (progress > move.best_progress) {
        // 只用超过历史最大值的有效进度刷新时间，且先检查旧时间戳。
        move.best_progress = progress;
        move.last_ms = now;
    }
    if (!MOTION_IsActive()) {
        // 捕线时由调用者在本拍接管，保留两轮输出直至新的循迹指令。
        if (move.result != MOTION_LINE) motor_break();
        return (MotionOutput){0};
    }
    return out;
}
