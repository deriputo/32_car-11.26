#include "mission_internal.h"
#include "main.h"

#include <math.h>

// 相对于圆心描述偏移，探头位序只在这里映射一次。
typedef enum { ON_PATH, OUTER_EDGE, OUTER_CENTER, INNER_CENTER, INNER_EDGE } CurveOffset;

static CurveOffset curve_offset(uint8_t mask)
{
    switch (mask) {
    case 1: case 3:  return CURVE_DASH_TURN_RIGHT ? INNER_EDGE : OUTER_EDGE;
    case 2:          return CURVE_DASH_TURN_RIGHT ? INNER_CENTER : OUTER_CENTER;
    case 4:          return CURVE_DASH_TURN_RIGHT ? OUTER_CENTER : INNER_CENTER;
    case 8: case 12: return CURVE_DASH_TURN_RIGHT ? OUTER_EDGE : INNER_EDGE;
    default:         return ON_PATH;
    }
}

static MissionOutput curve_track_wheels(uint8_t mask)
{
    // 各档均为标定前的内、外轮速度，跨白区和正常循迹使用相同的偏移分类。
    static const struct { float inner, outer; } speed[] = {
        [ON_PATH] = CURVE_CENTER_PAIR,
        [OUTER_EDGE] = CURVE_OUTER_EDGE_PAIR,
        [OUTER_CENTER] = CURVE_OUTER_CENTER_PAIR,
        [INNER_CENTER] = CURVE_INNER_CENTER_PAIR,
        [INNER_EDGE] = CURVE_INNER_EDGE_PAIR
    };
    const CurveOffset offset = curve_offset(mask);
    const float scale = mission.curve.slow ? CURVE_EXIT_SCALE : CURVE_SPEED_SCALE;
    const float inner = speed[offset].inner * scale, outer = speed[offset].outer * scale;
    return CURVE_DASH_TURN_RIGHT ? wheel_targets(outer, inner) : wheel_targets(inner, outer);
}

// 先用无符号增量跨过计数器回绕。正差表示仍在向圆心转，负差才表示向外修正。
static float arc_difference(const MissionSample *sample, uint32_t left, uint32_t right)
{
    const float dl = (float)(sample->left - left);
    const float dr = (float)(sample->right - right);
    return CURVE_DASH_TURN_RIGHT ? dl - dr : dr - dl;
}

float curve_turned_deg(const MissionSample *sample)
{
    const float diff = arc_difference(sample, mission.mark_l, mission.mark_r);
    return fmaxf(0.0f, diff) * 57.2957795f / (WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
}

static void mark_search(const MissionSample *sample)
{
    mission.curve.search_ms = HAL_GetTick();
    mission.curve.search_l = sample->left;
    mission.curve.search_r = sample->right;
}

static bool begin_gap_motion(CurvePhase phase)
{
    mission.curve.phase = phase;
    switch (phase) {
    case CURVE_OPEN:
        return MOTION_StartStraight(CURVE_OPEN_PPS,
            (uint32_t)ceilf(CURVE_INNER_SEARCH_CM * WHEEL_PULSES_PER_CM), true, 0);
    case CURVE_WIDE:
        return MOTION_StartArc(CURVE_DASH_TURN_RIGHT, CURVE_WIDE_RADIUS_CM,
                               CURVE_WIDE_MAX_DEG, CURVE_EXIT_PPS, true, CURVE_DASH_BLIND_DEG);
    case CURVE_TIGHT:
        return MOTION_StartArc(CURVE_DASH_TURN_RIGHT, CURVE_DASH_RECOVER_RADIUS_CM,
                               CURVE_DASH_RECOVER_MAX_DEG, CURVE_EXIT_PPS, true, CURVE_DASH_BLIND_DEG);
    case CURVE_NORMAL:
        return MOTION_StartArc(CURVE_DASH_TURN_RIGHT, CURVE_DASH_RADIUS_CM, CURVE_DASH_GAP_MAX_DEG,
                               mission.curve.slow ? CURVE_EXIT_PPS : CURVE_DASH_OUTER_PPS,
                               true, CURVE_DASH_BLIND_DEG);
    default:
        return false;
    }
}

// 单轮不动时差分计数会伪装成转角。与直行动作一致，起步前六个总脉冲允许量化误差。
static bool missing_wheel(const MissionSample *sample, float cm)
{
    return cm * WHEEL_PULSES_PER_CM >= 3.0f &&
        (sample->left == mission.curve.search_l || sample->right == mission.curve.search_r);
}

static float open_difference(const MissionSample *sample)
{
    const CurveContext *curve = &mission.curve;
    // 紧弧捕线时起算，包含等四拍白区时已经发生的回正。
    return curve->crossed_inside ? arc_difference(sample, curve->solid_l, curve->solid_r)
                                 : arc_difference(sample, curve->search_l, curve->search_r);
}

static MissionOutput step_gap(const MissionSample *sample)
{
    CurveContext *curve = &mission.curve;
    const uint32_t now = HAL_GetTick();
    if (curve->phase == CURVE_OPEN || curve->phase == CURVE_WIDE) {
        const float cm = distance_from(sample, curve->search_l, curve->search_r);
        if (now - curve->search_ms >= CURVE_INNER_SEARCH_MS || cm >= CURVE_INNER_SEARCH_CM)
            return fault();
        if (curve->phase == CURVE_OPEN) {
            if (missing_wheel(sample, cm)) return fault();
            // 紧弧内切须有至少一脉冲净反向轮差。未回正继续直行，不重复启动动作。
            const float limit = curve->crossed_inside ? -1.0f : 0.0f;
            if (!sample->mask && cm >= CURVE_OPEN_CM && open_difference(sample) <= limit) {
                MOTION_Abort();
                if (!begin_gap_motion(CURVE_WIDE)) return fault();
            }
        }
    }
    MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    if (MOTION_GetResult() == MOTION_DONE) {
        if (curve->phase != CURVE_NORMAL || !begin_gap_motion(CURVE_TIGHT)) return fault();
        wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    }
    if (MOTION_IsActive()) {
        if (curve->phase == CURVE_OPEN) {
            // 编码器同步仍有效。偏置到期后先拉直，不能反向过补。
            const float sign = CURVE_DASH_TURN_RIGHT ? -1.0f : 1.0f;
            if (sample->periods != 1) curve->bias_ms = now - CURVE_BIAS_MS;
            if (now - curve->bias_ms >= CURVE_BIAS_MS ||
                open_difference(sample) <= -2.0f)
                return equal_speed(CURVE_OPEN_PPS);
            const float delta = fminf(CURVE_OPEN_TRIM_PPS,
                fmaxf(0, CURVE_OPEN_TRIM_PPS + sign * (wheels.left - wheels.right) * 0.5f));
            return wheel_targets(CURVE_OPEN_PPS + sign * delta, CURVE_OPEN_PPS - sign * delta);
        }
        return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    }
    if (MOTION_GetResult() != MOTION_LINE) return fault();

    // 只有紧弧已有明确轮差且直接扫到内中灯，才把短暂的中灯当作内切趋势。
    curve->crossed_inside = sample->periods == 1 && curve->phase == CURVE_TIGHT &&
        curve_offset(sample->mask) == INNER_CENTER &&
        arc_difference(sample, curve->search_l, curve->search_r) >= 2.0f;
    // 弧形缺口计入总里程，连续实线从捕回当拍重新起算。
    mission.curve.solid_active = true;
    mission.curve.solid_l = sample->left;
    mission.curve.solid_r = sample->right;
    transition(TRK_CURVE_DASH);
    observe_line(sample);
    return curve_track_wheels(sample->mask);
}

MissionOutput start_curve_gap(const MissionSample *sample, CurvePhase phase)
{
    const uint32_t last_black_ms = mission.line.last_black_ms;
    transition(TRK_CROSS_CURVE_GAP);
    mark_search(sample);
    // 紧弧余转会消耗前几拍的反向差速，给它完整的短纠偏窗口。
    mission.curve.bias_ms = mission.curve.crossed_inside ? mission.curve.search_ms : last_black_ms;
    if (!begin_gap_motion(phase)) return fault();
    return step_gap(sample);
}

static MissionOutput enter_right_sign(const MissionSample *sample)
{
    const uint8_t history = mission.sign_history;
    mark(sample);
    transition(TRK_RIGHT_FIND_SIGN);
    mission.right_sign_armed = true;
    // A cutoff before the distance gate still opens detection on this sample.
    mission.sign_history = history | is_bar_mask(sample->mask);
    return reacquire(sample);
}

static MissionOutput align_center(const MissionSample *sample)
{
    // 从右侧刚扫回中线时，抑制立即向左过补。
    if (sample->periods != 1) mission.curve.exit_right_ticks = 0;
    if (sample->mask == 4) mission.curve.exit_right_ticks = CURVE_EXIT_DAMP_TICKS;
    else if (mission.curve.exit_right_ticks) --mission.curve.exit_right_ticks;
    mission.exit_bias = sample->mask == 4 ? 1 :
        (sample->mask == 2 && !mission.curve.exit_right_ticks ? -1 : 0);
    return wheel_targets(CURVE_EXIT_ALIGN_PPS + 2 * mission.exit_bias,
                         CURVE_EXIT_ALIGN_PPS - 2 * mission.exit_bias);
}

static bool exit_detected(const MissionSample *sample, float total_cm, float angle)
{
    if (total_cm < CURVE_EXIT_MIN_CM || sample->periods != 1) return false;
    const CurveOffset offset = curve_offset(sample->mask);
    return (offset == INNER_EDGE && angle >= CURVE_EXIT_EDGE_DEG) ||
           (offset == INNER_CENTER && angle >= CURVE_EXIT_CENTER_DEG);
}

// 出口与普通弧形缺口互斥。轮差目标只在进入时计算，短暂重见边灯不能延长期限。
static MissionOutput follow_exit(const MissionSample *sample)
{
    const CurveContext *curve = &mission.curve;
    const uint32_t age = HAL_GetTick() - curve->search_ms;
    const float cm = distance_from(sample, curve->search_l, curve->search_r);
    if (age >= CURVE_EXIT_MAX_MS || cm >= CURVE_EXIT_MAX_CM) return fault();
    if (missing_wheel(sample, cm)) return fault();
    if (!sample->mask) {
        begin_glide(sample);
        if (HAL_GetTick() - mission.glide_start_ms >= CURVE_INNER_SEARCH_MS ||
            distance_from(sample, mission.glide_l, mission.glide_r) >= CURVE_INNER_SEARCH_CM)
            return fault();
    } else if (is_plain_center(sample->mask)) {
        return align_center(sample);
    }
    mission.exit_bias = 0;
    if (sample->periods != 1) mission.curve.exit_right_ticks = 0;
    else if (mission.curve.exit_right_ticks) --mission.curve.exit_right_ticks;

    const CurveOffset offset = curve_offset(mission.line.last_mask);
    const float base = CURVE_EXIT_ALIGN_PPS;
    if (offset == INNER_EDGE && (age < CURVE_EXIT_TRIM_MS || sample->mask)) {
        // 边灯消失后仍按净转角回正，接近目标时逐渐卸掉差速，过目标不反打。
        const float trim = (mission.angle - curve->exit_goal_deg) / CURVE_EXIT_TAPER_DEG;
        const float cap = age < CURVE_EXIT_TRIM_MS ? 1.0f : 0.4f;
        const float factor = fminf(cap, fmaxf(0.0f, trim));
        const MotionOutput edge = curve_track_wheels(mission.line.last_mask).wheels;
        return wheel_targets(base + factor * (edge.left - base), base + factor * (edge.right - base));
    }
    if (sample->mask && offset == OUTER_EDGE) {
        const float turn = (sample->mask & 8U) ? CURVE_OPEN_TRIM_PPS : -CURVE_OPEN_TRIM_PPS;
        return wheel_targets(base + turn, base - turn);
    }
    return equal_speed(base);
}

MissionOutput follow_curve(const MissionSample *sample, float total_cm)
{
    CurveContext *curve = &mission.curve;
    const float angle = curve_turned_deg(sample);
    const bool armed = curve->phase == CURVE_EXIT ||
        (angle >= CURVE_SIGN_ARM_DEG && total_cm >= CURVE_DASH_MIN_TOTAL_CM);
    // 每拍只检查一次真实横线。回正达到目标、超时或超距都不能代替识标。
    if (sign_confirmed(armed, sample->mask)) {
        MOTION_Abort();
        return begin_settle(TRK_RIGHT_SETTLE);
    }
    mission.angle = angle;
    if (angle >= CURVE_SIGN_ARM_DEG) curve->slow = true;
    if (curve->phase == CURVE_EXIT) return follow_exit(sample);
    const bool from_gap = mission.state == TRK_CROSS_CURVE_GAP;
    MissionOutput captured;
    if (from_gap) {
        // 先让底层完成编码器和捕线校验，再决定是否交接出口。
        captured = step_gap(sample);
        if (mission.state != TRK_CURVE_DASH) return captured;
    } else if (curve->crossed_inside &&
        (sample->periods != 1 || (sample->mask && curve_offset(sample->mask) != INNER_CENTER) ||
         distance_from(sample, curve->solid_l, curve->solid_r) >= CURVE_OPEN_CM)) {
        curve->crossed_inside = false;
    }
    if (exit_detected(sample, total_cm, angle)) {
        mark_search(sample);
        curve->phase = CURVE_EXIT;
        curve->exit_goal_deg = fmaxf(CURVE_EXIT_TARGET_DEG, angle - CURVE_EXIT_MAX_TRIM_DEG);
        return follow_exit(sample);
    }
    if (angle >= CURVE_ARC_STOP_DEG && is_plain_center(sample->mask)) return enter_right_sign(sample);
    if (from_gap) return captured;
    if (sample->mask == 0U) {
        curve->solid_active = false;
        mission.exit_bias = curve->exit_right_ticks = 0;
        const CurveOffset offset = curve_offset(mission.line.last_mask);
        const bool inside = offset == INNER_EDGE || offset == INNER_CENTER;
        const unsigned gap_ticks = inside ? CURVE_INSIDE_GAP_TICKS : CURVE_GAP_WHITE_TICKS;
        if (total_cm >= TASK_TO_CURVE_CM && mission.line.white_ticks >= gap_ticks) {
            CurvePhase phase = CURVE_NORMAL;
            if (offset == OUTER_EDGE) phase = CURVE_TIGHT;
            if (offset == INNER_CENTER) phase = curve->crossed_inside ? CURVE_OPEN : CURVE_WIDE;
            if (offset == INNER_EDGE) phase = CURVE_OPEN;
            return start_curve_gap(sample, phase);
        }
        if (total_cm < TASK_TO_CURVE_CM && center_white_ready())
            return white_straight(sample, CENTER_WHITE_PPS);
        if (mission.line.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
        return total_cm < TASK_TO_CURVE_CM ? track(false) : curve_track_wheels(mission.line.last_mask);
    }
    if (!curve->solid_active) {
        curve->solid_l = sample->left;
        curve->solid_r = sample->right;
        curve->solid_active = true;
    }
    if (armed && distance_from(sample, curve->solid_l, curve->solid_r) >= CURVE_DASH_EXIT_SOLID_CM)
        return enter_right_sign(sample);

    // 连续实线在尚未触发出口时仍允许提前撤去圆弧前馈。
    if (armed && distance_from(sample, curve->solid_l, curve->solid_r) >= CURVE_EXIT_ALIGN_CM) {
        if (is_plain_center(sample->mask)) return align_center(sample);
        if (is_bar_mask(sample->mask)) return equal_speed(CURVE_EXIT_ALIGN_PPS);
    }
    return total_cm < TASK_TO_CURVE_CM ? track(false) : curve_track_wheels(sample->mask);
}
