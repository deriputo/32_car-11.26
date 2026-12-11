#include "mission_app.h"
#include "bt_app.h"
#include "main.h"
#include "sys_app.h"

#include <math.h>

typedef struct {
    bool on_bar, held, off_center_exit;
    uint32_t col1_l, col1_r;
    uint32_t edge_ms, col1_end_ms, bar2_end_l, bar2_end_r, bar2_end_ms;
    uint8_t completed, streak;
    uint32_t ticks, edge_l, edge_r, edge_ticks;
    uint32_t bar_l, bar_r, bar_start_tick, width_pulses[2], width_ticks[2];
    uint32_t bar_ticks[2], full_ticks[2];
    float edge_cm, col1_search_cm;
} TaskReader;

typedef enum {
    TURN_FIND_SIGN, TURN_SETTLE, TURN_FLASH, TURN_FIND_CORNER, TURN_ADVANCE, TURN_PIVOT
} TurnPhase;

typedef struct {
    MissionState first, next;
    float sign_min_cm, pivot_pps;
    bool right;
} TurnPlan;

static const TurnPlan turn_plans[] = {
    {TRK_RIGHT_FIND_SIGN, TRK_LEFT1_FIND_SIGN, RIGHT_SIGN_AFTER_CURVE_CM, CORNER_90_PIVOT_PPS, true},
    {TRK_LEFT1_FIND_SIGN, TRK_LEFT2_FIND_SIGN, LEFT1_SIGN_AFTER_TURN_CM, CORNER_90_PIVOT_PPS, false},
    {TRK_LEFT2_FIND_SIGN, TRK_ISLAND1_FIND, LEFT2_SIGN_AFTER_TURN_CM, LEFT2_CORNER_PIVOT_PPS, false},
};

static struct {
    enum { SEEK_FIRST, LEAVE_FIRST, SEEK_SECOND, SKIP_STRIPE } bars;
    float first_bar_cm;
    uint32_t first_bar_ms;
    bool bar_syncing;
    uint32_t bar_sync_l, bar_sync_r;
    MissionState state;
    bool needs_origin;
    uint32_t mark_l, mark_r;
    bool launch_seeking, gliding;
    uint32_t glide_l, glide_r, glide_start_ms;
    uint32_t recovery_l, recovery_r;
    uint32_t solid_l, solid_r;
    bool recovering, solid_active, arc_stopped, right_sign_armed;
    bool curve_arc_tightened;
    uint8_t curve_sign_streak, sign_clear_white_ticks;
    enum { ALIGN_TRACK, ALIGN_PROBE, ALIGN_RECENTER } align;
    bool align_probe_left;
    uint8_t ring_line_streak;
    uint32_t align_started_ms, align_ref_l, align_ref_r;
    uint32_t settle_started_ms, quiet_since_ms;
    bool sign_center_seen, sign_holding_straight, corner_candidate;
    uint8_t turn_streak;
    uint8_t white_ticks, last_mask;
    float last_valid_error;
    TaskReader task;
} mission;

static MissionState next_start = TRK_START_TO_DASH;
static const MissionOutput stopped = {.drive = MISSION_BRAKE};

static void transition(MissionState state)
{
    if ((state == TRK_CURVE_DASH && mission.state != TRK_CROSS_CURVE_GAP) ||
        (state == TRK_CROSS_CURVE_GAP && mission.state != TRK_CURVE_DASH)) {
        mission.curve_sign_streak = 0U;
        mission.arc_stopped = mission.solid_active = false;
    }
    mission.gliding = false;
    mission.state = state;
    mission.task = (TaskReader){0};
    mission.curve_arc_tightened = false;
    mission.bars = SEEK_FIRST;
    mission.bar_syncing = false;
    mission.align_probe_left = false;
    mission.ring_line_streak = 0U;
    mission.white_ticks = 0U;
    mission.last_mask = 0U;
    mission.corner_candidate = false;
    mission.turn_streak = 0U;
    mission.sign_clear_white_ticks = 0U;
    BT_Auto1Stage((uint8_t)state);
}

bool MISSION_SelectStartStage(uint16_t stage)
{
    if (stage != TRK_START_TO_DASH && stage != TRK_S_CURVE &&
        stage != TRK_TASK_CODE && stage != TRK_CURVE_DASH &&
        stage != TRK_RIGHT_FIND_SIGN && stage != TRK_LEFT1_FIND_SIGN &&
        stage != TRK_LEFT2_FIND_SIGN && stage != TRK_ISLAND1_FIND &&
        stage != TRK_ISLAND2_FIND && stage != TRK_FIND_FINISH) return false;
    next_start = (MissionState)stage;
    return true;
}

void MISSION_StartAuto1(void)
{
    const MissionState start = next_start;
    next_start = TRK_START_TO_DASH; // 跳段只影响下一次启动
    if (start <= TRK_TASK_CODE) saved_task_code = 0;
    mission.needs_origin = true;
    mission.recovering = mission.solid_active = false;
    mission.launch_seeking = true;
    mission.curve_sign_streak = 0U;
    mission.right_sign_armed = false;
    BT_SetLedPattern(LED_OFF);
    transition(start);
}

void MISSION_CancelAuto1(void)
{
    MOTION_Abort();
    mission.recovering = false;
    transition(TRK_INACTIVE);
}

static MissionOutput fault(void)
{
    MOTION_Abort();
    BT_SetLedPattern(LED_OFF);
    transition(TRK_FAULT);
    BT_Auto1Status("FAULT");
    return stopped;
}

static float distance_from(const MissionSample *sample, uint32_t left, uint32_t right)
{
    // 先做无符号减法，再转浮点，允许累积脉冲回绕。
    return ((float)(sample->left - left) + (float)(sample->right - right)) /
           (2.0f * WHEEL_PULSES_PER_CM);
}

static void mark(const MissionSample *sample)
{
    mission.mark_l = sample->left;
    mission.mark_r = sample->right;
}

static MissionOutput track(bool reset)
{
    return (MissionOutput){.drive = MISSION_TRACK, .reset_steering = reset};
}

static void observe_line(const MissionSample *sample)
{
    if (sample->mask == 0U) return;
    mission.last_mask = sample->mask;
    mission.last_valid_error = sample->line_error;
}

static MissionOutput reacquire(const MissionSample *sample)
{
    observe_line(sample);
    return track(true);
}

static bool side_pattern(uint8_t mask)
{
    return mask == 0x03U || mask == 0x07U || mask == 0x0CU || mask == 0x0EU;
}

static bool is_bar_mask(uint8_t mask)
{
    return (mask & ((mask >> 2) | (mask >> 3))) != 0U;
}

static bool is_plain_center(uint8_t mask)
{
    return mask == 2U || mask == 4U || mask == 6U;
}

static bool was_centered(void)
{
    return is_plain_center(mission.last_mask);
}

static bool is_dashed_stage(void)
{
    return mission.state == TRK_START_TO_DASH || mission.state == TRK_CURVE_DASH;
}

static bool center_white_ready(void)
{
    return mission.gliding || mission.last_mask == 0x06U ||
           (is_dashed_stage() && was_centered() && mission.white_ticks >= SINGLE_CENTER_WHITE_TICKS);
}

static MissionOutput wheel_targets(float left, float right)
{
    return (MissionOutput){.drive = MISSION_WHEELS, .wheels = {.left = left, .right = right}};
}

static MissionOutput curve_track_wheels(uint8_t mask)
{
    float inner, outer;
    switch (mask) {
    case CURVE_DASH_TURN_RIGHT ? 0x08U : 0x01U:
    case CURVE_DASH_TURN_RIGHT ? 0x0CU : 0x03U:
        inner = 12.0f;
        outer = 34.0f;
        break;
    case CURVE_DASH_TURN_RIGHT ? 0x04U : 0x02U:
        inner = 19.0f;
        outer = 32.0f;
        break;
    case CURVE_DASH_TURN_RIGHT ? 0x02U : 0x04U:
        inner = 30.0f;
        outer = 24.0f;
        break;
    case CURVE_DASH_TURN_RIGHT ? 0x01U : 0x08U:
    case CURVE_DASH_TURN_RIGHT ? 0x03U : 0x0CU:
        inner = 36.0f;
        outer = 16.0f;
        break;
    default:
        inner = 28.0f;
        outer = 30.0f;
        break;
    }
    inner *= CURVE_SPEED_SCALE;
    outer *= CURVE_SPEED_SCALE;
    return CURVE_DASH_TURN_RIGHT ? wheel_targets(outer, inner) : wheel_targets(inner, outer);
}

static MissionOutput synced_straight(const MissionSample *sample, float base_pps,
                                     uint32_t ref_l, uint32_t ref_r)
{
    const float dl = (float)(sample->left - ref_l);
    const float dr = (float)(sample->right - ref_r);
    const float correction = MOTION_SYNC_K * (dl - dr);
    return wheel_targets(fminf(MOTION_MAX_PPS, fmaxf(0.0f, base_pps - correction)),
                         fminf(MOTION_MAX_PPS, fmaxf(0.0f, base_pps + correction)));
}

static void begin_glide(const MissionSample *sample)
{
    if (mission.gliding) return;
    mission.gliding = true;
    mission.glide_l = sample->left;
    mission.glide_r = sample->right;
    mission.glide_start_ms = HAL_GetTick();
}

static MissionOutput white_straight(const MissionSample *sample, float pps)
{
    begin_glide(sample);
    if (distance_from(sample, mission.glide_l, mission.glide_r) >= CENTER_WHITE_MAX_CM ||
        HAL_GetTick() - mission.glide_start_ms >= CENTER_WHITE_MAX_MS) return fault();
    return synced_straight(sample, pps, mission.glide_l, mission.glide_r);
}

// 距离从首段扫线起点算。扫完后保持等速，直到碰线或触及本阶段硬上限。
static MissionOutput probe_dir(float cm, bool left_first)
{
    if (cm >= LAUNCH_SWEEP_R_CM + LAUNCH_SWEEP_L_CM)
        return wheel_targets(LAUNCH_WHITE_PPS, LAUNCH_WHITE_PPS);
    const bool sweep_left = cm < LAUNCH_SWEEP_R_CM ? left_first : !left_first;
    return sweep_left ? wheel_targets(LAUNCH_PROBE_INNER_PPS, LAUNCH_PROBE_OUTER_PPS)
                      : wheel_targets(LAUNCH_PROBE_OUTER_PPS, LAUNCH_PROBE_INNER_PPS);
}

static MissionOutput launch_white(const MissionSample *sample)
{
    begin_glide(sample);
    const float cm = distance_from(sample, mission.glide_l, mission.glide_r);
    if (cm >= LAUNCH_WHITE_MAX_CM || HAL_GetTick() - mission.glide_start_ms >= LAUNCH_WHITE_MAX_MS)
        return fault();
    if (cm < LAUNCH_STRAIGHT_CM)
        return synced_straight(sample, LAUNCH_WHITE_PPS, mission.glide_l, mission.glide_r);
    return probe_dir(cm - LAUNCH_STRAIGHT_CM, false);
}

static MissionOutput step_motion(const MissionSample *sample)
{
    const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    if (MOTION_IsActive()) return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    const MotionResult result = MOTION_GetResult();
    if (result == MOTION_DONE && !mission.recovering &&
        mission.state == TRK_CROSS_CURVE_GAP && !mission.curve_arc_tightened) {
        mission.curve_arc_tightened = true;
        if (!MOTION_StartArc(CURVE_DASH_TURN_RIGHT, CURVE_DASH_RECOVER_RADIUS_CM,
                             CURVE_DASH_RECOVER_MAX_DEG, CURVE_DASH_OUTER_PPS,
                             true, CURVE_DASH_BLIND_DEG)) return fault();
        return step_motion(sample);
    }
    if (result != MOTION_LINE) return fault();

    if (mission.recovering) {
        // 从路线行程里扣掉救车时实际转过的两轮脉冲。
        const uint32_t left = sample->left - mission.recovery_l;
        const uint32_t right = sample->right - mission.recovery_r;
        mission.mark_l += left;
        mission.mark_r += right;
        if (mission.state == TRK_TASK_CODE && mission.task.completed == 1U) {
            // 列间窗口也只计沿赛道前进的距离。
            mission.task.col1_l += left;
            mission.task.col1_r += right;
        }
        if (mission.state == TRK_ISLAND1_FIND || mission.state == TRK_ISLAND2_FIND) {
            mission.bars = SEEK_FIRST;
            mission.turn_streak = 0U;
            mission.bar_syncing = false;
        }
        mission.recovering = false;
        mission.white_ticks = 0U;
    } else {
        // 弧形缺口计入总里程，连续实线从捕回当拍重新起算。
        mission.solid_active = true;
        mission.solid_l = sample->left;
        mission.solid_r = sample->right;
        transition(TRK_CURVE_DASH);
        observe_line(sample);
        return curve_track_wheels(sample->mask);
    }
    return reacquire(sample);
}

static float mission_cruise_pps(float cm)
{
    switch (mission.state) {
    case TRK_TASK_CODE:
        return TASK_CRUISE_PPS;
    case TRK_RIGHT_FIND_SIGN:
    case TRK_LEFT1_FIND_SIGN:
    case TRK_LEFT2_FIND_SIGN:
    case TRK_ISLAND1_ALIGN:
    case TRK_ISLAND2_ALIGN:
        return SIGN_CRUISE_PPS;
    case TRK_ISLAND1_FIND:
        return cm >= ISLAND1_MIN_CM ? SIGN_CRUISE_PPS : 0.0f;
    case TRK_ISLAND2_FIND:
        return cm < ISLAND_EXIT_CALM_CM || cm >= ISLAND2_MIN_CM ? SIGN_CRUISE_PPS : 0.0f;
    case TRK_FIND_FINISH:
        return cm < ISLAND_EXIT_CALM_CM || cm >= FINISH_MIN_CM ? SIGN_CRUISE_PPS : 0.0f;
    default:
        return 0.0f;
    }
}

static MissionOutput track_or_recover(const MissionSample *sample)
{
    if (sample->mask == 0U && center_white_ready()) {
        const float cruise = mission_cruise_pps(distance_from(sample, mission.mark_l, mission.mark_r));
        return white_straight(sample, cruise > 0.0f ? cruise : CENTER_WHITE_PPS);
    }
    const bool has_side = mission.last_mask != 0U && mission.last_mask != 15U &&
        (side_pattern(mission.last_mask) || fabsf(mission.last_valid_error) >= 2.0f);
    const bool solid_single_center = !is_dashed_stage() &&
        (mission.last_mask == 0x02U || mission.last_mask == 0x04U);
    const unsigned recover_ticks = solid_single_center ? SINGLE_SOLID_RECOVER_TICKS : LINE_LOST_TICKS;
    if (mission.white_ticks == recover_ticks && (has_side || solid_single_center)) {
        if (!MOTION_StartTurn(mission.last_valid_error > 0.0f, CORNER_MAX_DEG,
                              false, true, CORNER_MIN_BLIND_DEG)) return fault();
        mission.recovery_l = sample->left;
        mission.recovery_r = sample->right;
        mission.recovering = true;
        return step_motion(sample);
    }
    if (!solid_single_center && mission.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
    return track(false);
}

static MissionOutput equal_speed(float pps)
{
    return wheel_targets(pps, pps);
}

static MissionOutput start_curve_gap(const MissionSample *sample, bool drifted_outside)
{
    const float radius = drifted_outside ? CURVE_DASH_RECOVER_RADIUS_CM : CURVE_DASH_RADIUS_CM;
    const float max_deg = drifted_outside ? CURVE_DASH_RECOVER_MAX_DEG : CURVE_DASH_GAP_MAX_DEG;
    if (!MOTION_StartArc(CURVE_DASH_TURN_RIGHT, radius, max_deg,
                         CURVE_DASH_OUTER_PPS, true, CURVE_DASH_BLIND_DEG)) return fault();
    transition(TRK_CROSS_CURVE_GAP);
    mission.curve_arc_tightened = drifted_outside;
    return step_motion(sample);
}

static void report_task_code(uint8_t code)
{
    saved_task_code = code;
    BT_TaskCode(code);
}

static MissionOutput task_fallback(const MissionSample *sample, bool cross_gap)
{
    report_task_code(TASK_FALLBACK_CODE);
    mark(sample);
    if (cross_gap) return start_curve_gap(sample, false);
    transition(TRK_CURVE_DASH);
    return reacquire(sample);
}

static MissionOutput read_task(const MissionSample *sample)
{
    TaskReader *task = &mission.task;
    const bool center = (sample->mask & 0x06U) != 0U;
    const uint8_t mask = sample->mask;
    const bool on_bar = is_bar_mask(mask);
    const float search_cm = distance_from(sample, mission.mark_l, mission.mark_r);
    uint8_t col = task->completed;
    const bool has_first = col != 0U || task->on_bar;
    const float win_cm = has_first ? distance_from(sample, task->col1_l, task->col1_r) : 0.0f;
    if (has_first && win_cm > TASK_CODE_WINDOW_CM + TASK_CODE_MARGIN_CM)
        return fault();
    if (col == 1U && !task->on_bar) {
        if (HAL_GetTick() - task->col1_end_ms >= CENTER_WHITE_MAX_MS) return fault();
        // 次列候选仍压线时按首拍位置判断，超窗后本拍可以重新作为首列候选。
        const float start_cm = on_bar && task->streak ? task->edge_cm : win_cm;
        if (start_cm > TASK_CODE_WINDOW_CM) {
            if (task->col1_search_cm >= TASK_FALLBACK_MIN_CM) return task_fallback(sample, false);
            *task = (TaskReader){.held = task->held};
            col = 0U;
        }
    }

    task->ticks += sample->periods;
    if (col < 2U) {
        // 从候选首拍计数，未确认前离带或漏拍重建候选时丢弃旧计数。
        if (!task->on_bar && (!on_bar || task->streak == 0U)) {
            task->bar_ticks[col] = 0U;
            task->full_ticks[col] = 0U;
        }
        if (on_bar) {
            task->bar_ticks[col] += sample->periods;
            if (mask == 0x0FU) task->full_ticks[col] += sample->periods;
        }
        if (col == 1U && task->on_bar && !on_bar && mask != 0U && !center)
            task->off_center_exit = true;
        if (on_bar == task->on_bar) {
            task->streak = 0U;
        } else {
            if (task->streak == 0U) {
                task->edge_l = sample->left;
                task->edge_r = sample->right;
                task->edge_ticks = task->ticks;
                task->edge_ms = HAL_GetTick();
                task->edge_cm = col == 0U ? search_cm : win_cm;
            }
            ++task->streak;
        }
        // 首列以候选首拍位置校验总搜索窗，确认拍可晚于窗末。
        if (col == 0U && !task->on_bar &&
            (task->streak ? task->edge_cm : search_cm) > TASK_SEARCH_MAX_CM)
            return task_fallback(sample, false);
        if (task->streak >= TASK_STRIPE_TICKS) {
            if (on_bar) {
                task->bar_l = task->edge_l;
                task->bar_r = task->edge_r;
                task->bar_start_tick = task->edge_ticks;
                if (col == 0U) {
                    if (distance_from(sample, task->edge_l, task->edge_r) >
                        TASK_CODE_WINDOW_CM + TASK_CODE_MARGIN_CM) return fault();
                    task->col1_l = task->edge_l;
                    task->col1_r = task->edge_r;
                    task->col1_search_cm = task->edge_cm;
                }
            } else {
                task->width_pulses[col] = (task->edge_l - task->bar_l) +
                                          (task->edge_r - task->bar_r);
                task->width_ticks[col] = task->edge_ticks - task->bar_start_tick;
                if (task->width_pulses[col] == 0U) return fault();
                if (col == 0U) {
                    task->col1_end_ms = HAL_GetTick();
                } else {
                    task->bar2_end_l = task->edge_l;
                    task->bar2_end_r = task->edge_r;
                    task->bar2_end_ms = task->edge_ms;
                }
                ++task->completed;
                if (task->completed == 1U && win_cm > TASK_CODE_WINDOW_CM) {
                    if (task->col1_search_cm >= TASK_FALLBACK_MIN_CM || search_cm > TASK_SEARCH_MAX_CM)
                        return task_fallback(sample, false);
                    *task = (TaskReader){.held = task->held};
                }
            }
            task->on_bar = on_bar;
            task->streak = 0U;
        }
    } else {
        if (mask != 0U && (!center || on_bar)) task->off_center_exit = true;
        task->streak = on_bar ? task->streak + 1U : 0U;
        if (task->streak >= TASK_STRIPE_TICKS) return fault();
    }
    const bool tracking = task->completed < 2U && !task->on_bar && task->streak == 0U;
    const bool searching = tracking && task->completed == 0U;
    const bool clean_white = task->completed == 2U && !task->off_center_exit && mask == 0U;
    const bool between_bars = tracking && task->completed == 1U && mask == 0U &&
        (is_bar_mask(mission.last_mask) || mission.last_mask == 0x06U);
    if (searching && mask == 0U && mission.gliding && search_cm >= TASK_FALLBACK_MIN_CM &&
        distance_from(sample, mission.glide_l, mission.glide_r) >= TASK_GAP_FALLBACK_CM)
        return task_fallback(sample, true);
    if (between_bars) return white_straight(sample, TASK_STRIPE_PPS);
    if (!tracking && !clean_white && mission.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
    if (clean_white) {
        if (HAL_GetTick() - task->bar2_end_ms >= CENTER_WHITE_MAX_MS) return fault();
        if (distance_from(sample, task->bar2_end_l, task->bar2_end_r) < TASK_CLEAR_WHITE_CM)
            return synced_straight(sample, TASK_STRIPE_PPS, task->bar2_end_l, task->bar2_end_r);
    }
    if (task->completed == 2U && ((center && !on_bar) || clean_white)) {
        const uint32_t lhs = task->full_ticks[0] * task->bar_ticks[1];
        const uint32_t rhs = task->full_ticks[1] * task->bar_ticks[0];
        const bool first_is_middle = lhs != rhs ? lhs > rhs :
            task->width_pulses[0] != task->width_pulses[1] ?
                task->width_pulses[0] < task->width_pulses[1] :
                task->width_ticks[0] <= task->width_ticks[1];
        report_task_code(first_is_middle ? 1U : 2U);
        if (clean_white) {
            mission.mark_l = task->bar2_end_l;
            mission.mark_r = task->bar2_end_r;
        } else {
            mark(sample);
        }
        const uint8_t trailing_white_ticks = mission.white_ticks;
        transition(TRK_CURVE_DASH);
        if (clean_white) {
            mission.white_ticks = trailing_white_ticks;
            return white_straight(sample, TASK_STRIPE_PPS);
        }
        return reacquire(sample);
    }
    if (on_bar || task->on_bar) {
        task->held = true;
        return equal_speed(TASK_STRIPE_PPS);
    }
    const bool reset = task->held;
    task->held = false;
    if (tracking) {
        MissionOutput out = track_or_recover(sample);
        out.reset_steering |= reset;
        return out;
    }
    return track(reset);
}

static MissionOutput begin_settle(MissionState state);

static float curve_turned_deg(const MissionSample *sample)
{
    const uint32_t dl = sample->left - mission.mark_l;
    const uint32_t dr = sample->right - mission.mark_r;
    const uint32_t outer = CURVE_DASH_TURN_RIGHT ? dl : dr;
    const uint32_t inner = CURVE_DASH_TURN_RIGHT ? dr : dl;
    return outer > inner ? (outer - inner) * 57.2957795f / (WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM) : 0.0f;
}

static MissionOutput enter_right_sign(const MissionSample *sample)
{
    mark(sample);
    transition(TRK_RIGHT_FIND_SIGN);
    mission.right_sign_armed = true;
    mission.turn_streak = mission.curve_sign_streak ? mission.curve_sign_streak : is_bar_mask(sample->mask);
    return reacquire(sample);
}

static MissionOutput follow_curve(const MissionSample *sample, float total_cm)
{
    const float angle = curve_turned_deg(sample);
    // 两个状态共用同一次采样；捕线或切段的那拍也参与识标。
    const bool sign = angle >= CURVE_SIGN_ARM_DEG && total_cm >= CURVE_DASH_MIN_TOTAL_CM &&
                      is_bar_mask(sample->mask);
    mission.curve_sign_streak = sign ? mission.curve_sign_streak + 1U : 0U;
    if (mission.curve_sign_streak >= TURN_SIGN_TICKS) {
        MOTION_Abort();
        return begin_settle(TRK_RIGHT_SETTLE);
    }
    if (angle >= CURVE_ARC_STOP_DEG) mission.arc_stopped = true;
    if (mission.state == TRK_CROSS_CURVE_GAP) {
        if (!mission.arc_stopped) return step_motion(sample);
        MOTION_Abort();
        if (sample->mask != 0U) return enter_right_sign(sample);
        transition(TRK_CURVE_DASH);
    }
    if (sample->mask == 0U) {
        mission.solid_active = false;
        if (mission.arc_stopped) return white_straight(sample, CENTER_WHITE_PPS);
        const uint8_t inside_center = CURVE_DASH_TURN_RIGHT ? 0x02U : 0x04U;
        const uint8_t outside_center = CURVE_DASH_TURN_RIGHT ? 0x04U : 0x02U;
        const bool inside_outer = CURVE_DASH_TURN_RIGHT
            ? (mission.last_mask == 0x01U || mission.last_mask == 0x03U)
            : (mission.last_mask == 0x08U || mission.last_mask == 0x0CU);
        const unsigned gap_ticks = inside_outer ? CURVE_INSIDE_OUTER_WHITE_TICKS :
                                  mission.last_mask == inside_center ? CURVE_INSIDE_WHITE_TICKS :
                                  mission.last_mask == outside_center ? SINGLE_CENTER_WHITE_TICKS :
                                  CURVE_GAP_WHITE_TICKS;
        if (total_cm >= TASK_TO_CURVE_CM && mission.white_ticks >= gap_ticks) {
            const bool drifted_outside = CURVE_DASH_TURN_RIGHT
                ? mission.last_valid_error >= 2.0f : mission.last_valid_error <= -2.0f;
            return start_curve_gap(sample, drifted_outside);
        }
        if (total_cm < TASK_TO_CURVE_CM && center_white_ready())
            return white_straight(sample, CENTER_WHITE_PPS);
        if (mission.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
        return total_cm < TASK_TO_CURVE_CM ? track(false) : curve_track_wheels(mission.last_mask);
    }
    if (!mission.solid_active) {
        mission.solid_l = sample->left;
        mission.solid_r = sample->right;
        mission.solid_active = true;
    }
    if (mission.arc_stopped || (angle >= CURVE_SIGN_ARM_DEG &&
        distance_from(sample, mission.solid_l, mission.solid_r) >= CURVE_DASH_EXIT_SOLID_CM))
        return enter_right_sign(sample);

    return total_cm < TASK_TO_CURVE_CM ? track(false) : curve_track_wheels(sample->mask);
}

static void turn_transition(const TurnPlan *plan, TurnPhase phase)
{
    transition((MissionState)(plan->first + phase));
}

static bool turn_confirmed(bool matches, uint8_t ticks)
{
    mission.turn_streak = matches ? mission.turn_streak + 1U : 0U;
    return mission.turn_streak >= ticks;
}

static MissionOutput step_pivot(const TurnPlan *plan, const MissionSample *sample)
{
    const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    if (MOTION_IsActive()) return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    if (MOTION_GetResult() != MOTION_LINE) return fault();

    mark(sample);
    transition(plan->next);
    return reacquire(sample);
}

static MissionOutput start_pivot(const TurnPlan *plan, const MissionSample *sample)
{
    if (!MOTION_StartPivot(plan->right, CORNER_90_MAX_DEG, plan->pivot_pps,
                           true, CORNER_90_MIN_BLIND_DEG))
        return fault();
    turn_transition(plan, TURN_PIVOT);
    return step_pivot(plan, sample);
}

static MissionOutput find_corner(const TurnPlan *plan, const MissionSample *sample, float cm)
{
    const uint8_t wide = plan->right ? RIGHT_90_MASK_WIDE : LEFT_90_MASK_WIDE;
    const uint8_t narrow = plan->right ? RIGHT_90_MASK_NARROW : LEFT_90_MASK_NARROW;
    const uint8_t mask = sample->mask;
    const bool corner_pattern = mask == wide || mask == narrow;
    // 单外侧探头可能仍压着中心线，交给循迹 PID 纠偏。
    const bool sign_pattern = mask == 15U || side_pattern(mask);
    const bool within_clear = cm < SIGN_CLEAR_CM;
    const bool last_outer = mission.last_mask == 0x01U || mission.last_mask == 0x08U;
    // 若标志跨过里程门槛，仍等重新看到中心线再开放直角检测。
    // 单外侧丢线期间不靠全白样本解锁，给普通救车留出确认时间。
    if (within_clear && sign_pattern) mission.sign_center_seen = false;
    if (within_clear || mask != 0U || last_outer) mission.sign_clear_white_ticks = 0U;
    else if (mission.sign_clear_white_ticks < SIGN_CLEAR_WHITE_TICKS) ++mission.sign_clear_white_ticks;
    if (is_plain_center(mask) || mission.sign_clear_white_ticks >= SIGN_CLEAR_WHITE_TICKS)
        mission.sign_center_seen = true;

    const bool corner_armed = !within_clear && mission.sign_center_seen;
    if (mask != 0U) {
        // 只允许用开放直角检测之后读到的特征做全白兜底。
        mission.corner_candidate = corner_armed &&
            (corner_pattern || mask == (plan->right ? 8U : 1U) || mask == 15U);
    }
    if (!corner_armed && cm >= SIGN_CLEAR_MAX_CM) return fault();
    if (!corner_armed && sign_pattern) {
        mission.turn_streak = 0U;
        mission.sign_holding_straight = true;
        return equal_speed(SIGN_CLEAR_PPS);
    }

    // 急弯仅扫到一拍便冲出线时，车轴已接近拐点，跳过前移。
    if (corner_armed && mission.white_ticks >= CORNER_LOST_WHITE_TICKS && mission.corner_candidate)
        return start_pivot(plan, sample);
    const bool corner = corner_armed && corner_pattern;
    if (turn_confirmed(corner, CORNER_90_TICKS)) {
        if (CORNER_90_ADVANCE_CM <= 0.0f) return start_pivot(plan, sample);
        const uint32_t goal = (uint32_t)ceilf(CORNER_90_ADVANCE_CM * WHEEL_PULSES_PER_CM);
        if (!MOTION_StartStraight(CORNER_90_ADVANCE_PPS, goal, false, 0U)) return fault();
        turn_transition(plan, TURN_ADVANCE);
        const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
        return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    }
    if (corner) {
        mission.sign_holding_straight = true;
        return equal_speed(CORNER_90_ADVANCE_PPS);
    }
    if (mask == 0U) {
        if (corner_armed && mission.corner_candidate) return track(false);
        if (!corner_armed && last_outer) return track_or_recover(sample);
        return white_straight(sample, SIGN_CLEAR_PPS);
    }
    const bool reset = mission.sign_holding_straight;
    mission.sign_holding_straight = false;
    return track(reset);
}

static MissionOutput begin_settle(MissionState state)
{
    mission.settle_started_ms = mission.quiet_since_ms = HAL_GetTick();
    transition(state);
    return stopped;
}

static MissionOutput settle_then_flash(const MissionSample *sample, LedPattern pattern, MissionState next)
{
    const uint32_t now = HAL_GetTick();
    // 余转或漏拍都使本段静止时间无效，必须重新观察连续 200 ms。
    if (sample->wheel_pulses || sample->periods != 1U) mission.quiet_since_ms = now;
    if (now - mission.settle_started_ms >= SETTLE_TIMEOUT_MS) return fault();
    if (now - mission.quiet_since_ms >= SETTLE_MS) {
        BT_SetLedPattern(pattern);
        transition(next);
    }
    return stopped;
}

static MissionOutput follow_turn(const MissionSample *sample, float cm)
{
    const TurnPlan *plan = NULL;
    for (unsigned i = 0; i < sizeof(turn_plans) / sizeof(turn_plans[0]); ++i) {
        const MissionState first = turn_plans[i].first;
        if (mission.state >= first && mission.state <= first + TURN_PIVOT) {
            plan = &turn_plans[i];
            break;
        }
    }
    if (plan == NULL) return stopped;

    switch ((TurnPhase)(mission.state - plan->first)) {
    case TURN_FIND_SIGN: {
        const bool armed = (plan->right && mission.right_sign_armed) || cm >= plan->sign_min_cm;
        const bool sign = armed && is_bar_mask(sample->mask);
        if (turn_confirmed(sign, TURN_SIGN_TICKS)) {
            return begin_settle((MissionState)(plan->first + TURN_SETTLE));
        }
        return sign ? equal_speed(SIGN_CRUISE_PPS) : track_or_recover(sample);
    }
    case TURN_SETTLE:
        return settle_then_flash(sample, plan->right ? LED_TURN_RIGHT : LED_TURN_LEFT,
                                 (MissionState)(plan->first + TURN_FLASH));
    case TURN_FLASH:
        if (!LED_IsComplete()) return stopped;
        mark(sample);
        mission.sign_center_seen = false;
        mission.sign_holding_straight = true;
        turn_transition(plan, TURN_FIND_CORNER);
        return equal_speed(SIGN_CLEAR_PPS);
    case TURN_FIND_CORNER:
        return find_corner(plan, sample, cm);
    case TURN_ADVANCE: {
        const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
        if (MOTION_IsActive()) return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
        if (MOTION_GetResult() != MOTION_DONE) return fault();
        return start_pivot(plan, sample);
    }
    case TURN_PIVOT:
        return step_pivot(plan, sample);
    }
    return stopped;
}

// 两处双横线采用相同的“黑、离开、再黑”消抖。距离从首条确认时算起。
static bool double_bar(const MissionSample *sample, float cm)
{
    const bool black = is_bar_mask(sample->mask);
    if ((mission.bars == LEAVE_FIRST || mission.bars == SEEK_SECOND) &&
        cm - mission.first_bar_cm > DOUBLE_LINE_MAX_GAP_CM) {
        // 一条过宽的黑带不能在窗口超时后被重复计数。
        mission.bars = mission.bars == LEAVE_FIRST && black ? SKIP_STRIPE : SEEK_FIRST;
        mission.turn_streak = 0;
    }
    switch (mission.bars) {
    case SEEK_FIRST:
        if (turn_confirmed(black, DOUBLE_LINE_TICKS)) {
            mission.first_bar_cm = cm;
            mission.first_bar_ms = HAL_GetTick();
            mission.bars = LEAVE_FIRST;
            mission.turn_streak = 0;
        }
        break;
    case SKIP_STRIPE:
    case LEAVE_FIRST:
        if (turn_confirmed(!black, DOUBLE_LINE_TICKS)) {
            mission.bars = mission.bars == SKIP_STRIPE ? SEEK_FIRST : SEEK_SECOND;
            mission.turn_streak = 0;
        }
        break;
    case SEEK_SECOND:
        if (black && cm - mission.first_bar_cm < DOUBLE_LINE_MIN_GAP_CM) {
            mission.bars = LEAVE_FIRST;
            mission.turn_streak = 0U;
            break;
        }
        return turn_confirmed(black, DOUBLE_LINE_TICKS);
    }
    return false;
}

typedef struct {
    MissionState find, next;
    float min_cm;
    bool reverse_order;
} IslandPlan;

static const IslandPlan islands[] = {
    {TRK_ISLAND1_FIND, TRK_ISLAND2_FIND, ISLAND1_MIN_CM, false},
    {TRK_ISLAND2_FIND, TRK_FIND_FINISH, ISLAND2_MIN_CM, true},
};

typedef enum { FIND_BARS, ENTER_ISLAND, FIRST_RING, ALIGN_RINGS, SECOND_RING } IslandPhase;

static MissionOutput motion_wheels(const MissionSample *sample)
{
    uint8_t mask = sample->mask;
    if (mission.state == TRK_ISLAND1_FIRST || mission.state == TRK_ISLAND1_SECOND ||
        mission.state == TRK_ISLAND2_FIRST || mission.state == TRK_ISLAND2_SECOND) {
        // 过滤正压、斜压横带及横带尾沿的短暂中线信号。
        const uint8_t center = is_bar_mask(sample->mask) ? 0U : (sample->mask & 0x06U);
        if (center == 0U) mission.ring_line_streak = 0U;
        else if (mission.ring_line_streak < ISLAND_RING_CAPTURE_TICKS) ++mission.ring_line_streak;
        mask = mission.ring_line_streak >= ISLAND_RING_CAPTURE_TICKS ? center : 0U;
    }
    return (MissionOutput){.drive = MISSION_WHEELS,
                           .wheels = MOTION_Update(sample->left, sample->right, mask)};
}

static MissionOutput start_distance(const MissionSample *sample, MissionState next, float cm, float pps)
{
    if (!(cm > 0.0f) ||
        !MOTION_StartStraight(pps, (uint32_t)ceilf(cm * WHEEL_PULSES_PER_CM), false, 0U))
        return fault();
    transition(next);
    return motion_wheels(sample);
}

static MissionOutput start_ring(const IslandPlan *plan, const MissionSample *sample, IslandPhase ring)
{
    bool right = saved_task_code == 2;
    if (plan->reverse_order) right = !right;
    if (ring == SECOND_RING) right = !right;
    const float radius = right ? ISLAND_RIGHT_RADIUS_CM : ISLAND_LEFT_RADIUS_CM;
    if (!MOTION_StartArc(right, radius, ISLAND_RING_MAX_DEG, ISLAND_RING_OUTER_PPS,
                         true, ISLAND_RING_BLIND_DEG)) return fault();
    transition((MissionState)(plan->find + ring));
    return motion_wheels(sample);
}

static MissionOutput align_rings(const IslandPlan *plan, const MissionSample *sample, float cm)
{
    if (cm > ISLAND_ALIGN_MAX_CM || HAL_GetTick() - mission.align_started_ms >= ISLAND_ALIGN_MAX_MS)
        return fault();
    const bool can_glide = mission.last_mask == 0x06U || mission.gliding;
    if (sample->mask == 0U &&
        ((mission.align == ALIGN_TRACK && cm >= ISLAND_ALIGN_PROBE_CM) ||
         (mission.align == ALIGN_RECENTER && !can_glide && mission.white_ticks >= LINE_LOST_TICKS))) {
        mission.align = ALIGN_PROBE;
        mission.align_probe_left = mission.last_valid_error < 0.0f;
        mission.align_ref_l = sample->left;
        mission.align_ref_r = sample->right;
    }
    if (mission.align == ALIGN_PROBE) {
        if (sample->mask == 0U)
            return probe_dir(distance_from(sample, mission.align_ref_l, mission.align_ref_r),
                             mission.align_probe_left);
        mission.align = ALIGN_RECENTER;
        mission.align_ref_l = sample->left;
        mission.align_ref_r = sample->right;
        return reacquire(sample);
    }
    const bool aligned = mission.align == ALIGN_RECENTER
        ? distance_from(sample, mission.align_ref_l, mission.align_ref_r) >= ISLAND_ALIGN_RECENTER_CM
        : cm >= ISLAND_MID_ALIGN_CM;
    if (aligned && is_plain_center(sample->mask)) return start_ring(plan, sample, SECOND_RING);
    if (sample->mask == 0U && can_glide) return white_straight(sample, SIGN_CRUISE_PPS);
    return track(false);
}

static MissionOutput follow_island(const IslandPlan *plan, const MissionSample *sample, float cm)
{
    const IslandPhase phase = (IslandPhase)(mission.state - plan->find);
    if (phase == FIND_BARS) {
        if (cm < plan->min_cm) return track_or_recover(sample);
        if (mission.bars != SEEK_FIRST &&
            HAL_GetTick() - mission.first_bar_ms >= CENTER_WHITE_MAX_MS) return fault();
        if (double_bar(sample, cm)) {
            if (saved_task_code != 1 && saved_task_code != 2) return fault();
            if (ISLAND_ENTRY_CM <= 0.0f) return start_ring(plan, sample, FIRST_RING);
            return start_distance(sample, (MissionState)(plan->find + ENTER_ISLAND),
                                  ISLAND_ENTRY_CM, DOUBLE_LINE_PPS);
        }
        const bool centered_gap = sample->mask == 0U &&
            (mission.bars == LEAVE_FIRST || mission.bars == SEEK_SECOND) &&
            (is_bar_mask(mission.last_mask) || mission.last_mask == 0x06U);
        if (is_bar_mask(sample->mask) || centered_gap) {
            if (!mission.bar_syncing) {
                mission.bar_sync_l = sample->left;
                mission.bar_sync_r = sample->right;
                mission.bar_syncing = true;
            }
            return synced_straight(sample, SIGN_CRUISE_PPS, mission.bar_sync_l, mission.bar_sync_r);
        }
        mission.bar_syncing = false;
        return track_or_recover(sample);
    }
    if (phase == ALIGN_RINGS) return align_rings(plan, sample, cm);
    const MissionOutput out = motion_wheels(sample);
    if (MOTION_IsActive()) return out;
    if (phase == ENTER_ISLAND)
        return MOTION_GetResult() == MOTION_DONE ? start_ring(plan, sample, FIRST_RING) : fault();
    // 两环均须实际捕回中央实线。仅编码器到角度上限时停车报错。
    if (MOTION_GetResult() != MOTION_LINE) return fault();
    if (phase == FIRST_RING) {
        if (ISLAND_MID_ALIGN_CM <= 0.0f && is_plain_center(sample->mask))
            return start_ring(plan, sample, SECOND_RING);
        mission.align = ALIGN_TRACK;
        mission.align_started_ms = HAL_GetTick();
    }
    mark(sample);
    transition(phase == FIRST_RING ? (MissionState)(plan->find + ALIGN_RINGS) : plan->next);
    return reacquire(sample);
}

static MissionOutput update_stage(const MissionSample *sample, float cm)
{
    if (mission.recovering) return step_motion(sample);
    switch (mission.state) {
    case TRK_START_TO_DASH:
        if (cm >= START_TO_S_CURVE_CM && sample->mask != 0U) {
            mark(sample);
            transition(TRK_S_CURVE);
            return reacquire(sample);
        }
        return track_or_recover(sample);
    case TRK_S_CURVE:
        if (cm >= S_CURVE_MIN_CM && sample->mask != 0U) {
            mark(sample);
            transition(TRK_TASK_CODE);
            observe_line(sample);
            return read_task(sample);
        }
        return track_or_recover(sample);
    case TRK_TASK_CODE:
        return read_task(sample);
    case TRK_CURVE_DASH: case TRK_CROSS_CURVE_GAP:
        return follow_curve(sample, cm);
    case TRK_ISLAND1_FIND: case TRK_ISLAND1_ENTER: case TRK_ISLAND1_FIRST:
    case TRK_ISLAND1_ALIGN: case TRK_ISLAND1_SECOND:
        return follow_island(&islands[0], sample, cm);
    case TRK_ISLAND2_FIND: case TRK_ISLAND2_ENTER: case TRK_ISLAND2_FIRST:
    case TRK_ISLAND2_ALIGN: case TRK_ISLAND2_SECOND:
        return follow_island(&islands[1], sample, cm);
    case TRK_FIND_FINISH: {
        const bool stripe = cm >= FINISH_MIN_CM && sample->mask == 0x0FU;
        if (turn_confirmed(stripe, ZEBRA_ENTRY_TICKS))
            return start_distance(sample, TRK_CROSS_FINISH, FINISH_CROSS_CM, FINISH_CROSS_PPS);
        return stripe ? equal_speed(SIGN_CRUISE_PPS) : track_or_recover(sample);
    }
    case TRK_CROSS_FINISH: {
        const MissionOutput out = motion_wheels(sample);
        if (MOTION_IsActive()) return out;
        return MOTION_GetResult() == MOTION_DONE ? begin_settle(TRK_FINISH_SETTLE) : fault();
    }
    case TRK_FINISH_SETTLE:
        return settle_then_flash(sample, LED_FINISH, TRK_FINISH_FLASH);
    case TRK_FINISH_FLASH:
        if (LED_IsComplete()) {
            transition(TRK_DONE);
            BT_Auto1Status("DONE");
        }
        return stopped;
    default:
        return follow_turn(sample, cm);
    }
}

MissionOutput MISSION_UpdateAuto1(const MissionSample *sample)
{
    if (mission.state == TRK_INACTIVE || mission.state == TRK_DONE ||
        mission.state == TRK_FAULT) return stopped;

    if (mission.needs_origin) {
        mark(sample);
        mission.needs_origin = false;
    }
    if (sample->periods != 1U) {
        mission.white_ticks = 0U;
        mission.last_mask = 0U;
        mission.corner_candidate = false;
        mission.solid_active = false;
        mission.turn_streak = 0U;
        mission.sign_clear_white_ticks = 0U;
        mission.curve_sign_streak = 0U;
        mission.ring_line_streak = 0U;
        mission.task.streak = 0U;
    }
    if (sample->mask != 0U) mission.white_ticks = 0U;
    else if (mission.white_ticks < UINT8_MAX) ++mission.white_ticks;
    if (mission.launch_seeking && sample->mask == 0U) return launch_white(sample);
    const bool regained = sample->mask != 0U && (mission.gliding || mission.launch_seeking);
    if (sample->mask != 0U) {
        mission.launch_seeking = false;
        mission.gliding = false;
    }
    observe_line(sample);
    const float cm = distance_from(sample, mission.mark_l, mission.mark_r);

    MissionOutput out = update_stage(sample, cm);
    if (out.drive == MISSION_TRACK) {
        out.reset_steering |= regained;
        out.cruise_pps = mission_cruise_pps(distance_from(sample, mission.mark_l, mission.mark_r));
    }
    return out;
}
