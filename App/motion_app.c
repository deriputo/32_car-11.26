#include "motion_app.h"
#include "main.h"
#include "motor_app.h"
#include <math.h>

/* 底层动作类型：同步直行 / 定比圆弧 / 单轮定点转弯 / 原地正反转掉头 */
typedef enum { STRAIGHT, ARC, PIVOT, SPIN } Action;
static struct {
    Action action;
    MotionResult result;
    bool right, capture, first;  // right=向右转；capture=允许捕线提前结束；first=首拍建立脉冲起点
    float speed, goal, blind, ratio, best_progress;  // goal=目标脉冲；blind=捕线盲区；best_progress=历史最大进度
    uint32_t start_ms, last_ms, start_l, start_r;    // start_ms=总计时起点；last_ms=上次有效进展时刻
} move;

/* 角度(度)换算为对应的两轮行程差脉冲数：ΔS = (deg * pi / 180) * 轮距W */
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
    // 差速几何：内轮半径 = R - W/2，外轮半径 = R + W/2，速比 ratio = v_in / v_out
    move.ratio = (radius - half) / (radius + half);
    return true;
}

bool MOTION_StartTurn(bool right, float degrees, bool spin, bool capture, float blind)
{
    return degrees > 0 && begin(spin ? SPIN : PIVOT, right, MOTION_PIVOT_PPS,
                                angle_pulses(degrees), capture, angle_pulses(blind));
}

bool MOTION_StartPivot(bool right, float degrees, float speed, bool capture, float blind)
{
    return degrees > 0 && begin(PIVOT, right, speed,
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

/* 动作结束时校验编码器路径是否有效，防止单轮断线/卡死凑满计数误报完成 */
static bool encoder_path_valid(float outer, float inner, bool caught)
{
    // 1) 直行和原地掉头要求双轮均参与；总脉冲 < 6（单轮约 3 脉冲）时容许低分辨率码盘量化误差。
    if (move.action == SPIN || move.action == STRAIGHT) {
        return outer + inner < 6.0f || (outer > 0.0f && inner > 0.0f);
    }
    if (move.action == ARC) {
        // 提前捕线允许起步时内轮略快，明显反向已在调用前拦截。
        const bool inner_valid = inner > 0.0f || move.ratio * outer < 3.0f;
        return inner_valid && (caught ? (outer > 0.0f || inner < 3.0f) : outer >= inner);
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
    // 1. 计算相对起点的左右轮累计脉冲增量（无符号减法自动处理 32 位溢出回绕）
    float dl = (uint32_t)(left - move.start_l);
    float dr = (uint32_t)(right - move.start_r);
    float outer = move.right ? dl : dr;  // 右转时左轮为外轮，左转时右轮为外轮
    float inner = move.right ? dr : dl;
    float progress, vout = move.speed, vin = 0;
    bool line = mask != 0;               // 直线/圆弧默认扫到任意探头压黑即视为见线
    bool reverse_fault = false;

    // 2. 按动作类型计算“当前进度 progress”与左右轮目标输出
    if (move.action == STRAIGHT) {
        progress = (dl + dr) * 0.5f;     // 直线进度 = 两轮平均脉冲
        float correction = MOTION_SYNC_K * (dl - dr);  // 左轮跑快了就减左加右，保持走直
        out.left = bounded(move.speed - correction);
        out.right = bounded(move.speed + correction);
    } else {
        if (move.action == ARC) {
            // 有向转角进度 = outer - inner；起步内轮先抖动时保持 0 进度，持续反向 >= 6 脉冲判故障
            progress = outer > inner ? outer - inner : 0.0f;
            reverse_fault = inner - outer >= 6.0f;
            // 按理论速比纠偏：若内轮偏快(inner > ratio*outer)，则减内轮、加外轮
            float correction = MOTION_SYNC_K * (inner - move.ratio * outer);
            vin = bounded(move.ratio * move.speed - correction);
            vout = bounded(move.speed + correction);
        } else {
            // 转向/掉头捕线要求：中间两路(bit1/bit2, 掩码 0x06)压黑且非全黑(0x0F)，精准对正中心线
            line = (mask & 6U) && mask != 15U;
            // 单轮定点转弯(PIVOT)内轮刹停，进度仅看外轮；
            // 原地正反转(SPIN)因单相编码器反转仍正计数，进度必须取两轮脉冲之和(outer + inner)
            progress = outer;
            if (move.action == SPIN) {
                progress = outer + inner;
                vin = -SPIN_PWM;
                vout = SPIN_PWM;
                out.direct_pwm = true;   // 跳过单向速度环，直接给电机输出正负对称 PWM
            }
        }
        out.left = move.right ? vout : vin;
        out.right = move.right ? vin : vout;
    }

    // 3. 结束条件裁决（优先级：超时 > 反向故障 > 捕线/到位 > 刷新进度看门狗）
    const bool reached_limit = move.goal > 0.0f && progress >= move.goal;
    // 捕线允许超过盲区且不超过“目标上限 + 2 脉冲”（兜住单拍 20ms 的正常采样跨界）
    const bool caught = move.capture && line && progress >= move.blind &&
                        (move.goal == 0.0f || progress <= ceilf(move.goal) + 2.0f);
    if (now - move.start_ms >= MOTION_TIMEOUT_MS || now - move.last_ms >= MOTION_STALL_MS) {
        move.result = MOTION_TIMEOUT;
    } else if (reverse_fault) {
        move.result = MOTION_FAULT;
    } else if (caught || reached_limit) {
        move.result = !encoder_path_valid(outer, inner, caught) ? MOTION_FAULT :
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
