#include "mission_app.h"
#include "bt_app.h"
#include "main.h"
#include "sys_app.h"

#include <math.h>

typedef struct {
    bool on_bar, held, off_center_exit;
    uint32_t edge_ms, col1_end_ms, bar2_end_l, bar2_end_r, bar2_end_ms;
    uint8_t completed, streak;
    uint32_t ticks, edge_l, edge_r, edge_ticks;
    uint32_t bar_l, bar_r, bar_ticks, width_pulses[2], width_ticks[2];
    float edge_cm;
} TaskReader;

typedef enum {
    TURN_FIND_SIGN, TURN_SETTLE, TURN_FLASH, TURN_FIND_CORNER, TURN_ADVANCE, TURN_PIVOT
} TurnPhase;

typedef struct {
    MissionState first, next;
    float sign_min_cm;
    bool right;
} TurnPlan;

static const TurnPlan turn_plans[] = {
    {TRK_RIGHT_FIND_SIGN, TRK_LEFT1_FIND_SIGN, RIGHT_SIGN_AFTER_CURVE_CM, true},
    {TRK_LEFT1_FIND_SIGN, TRK_LEFT2_FIND_SIGN, LEFT1_SIGN_AFTER_TURN_CM, false},
    {TRK_LEFT2_FIND_SIGN, TRK_ISLAND1_FIND, LEFT2_SIGN_AFTER_TURN_CM, false},
};

static struct {
    enum { SEEK_FIRST, LEAVE_FIRST, SEEK_SECOND, SKIP_STRIPE } bars;
    float first_bar_cm;
    uint32_t first_bar_ms;
    MissionState state;
    bool needs_origin;
    uint32_t mark_l, mark_r;
    bool launch_seeking, gliding;
    uint32_t glide_l, glide_r, glide_start_ms;
    uint32_t recovery_l, recovery_r;
    uint32_t solid_l, solid_r;
    bool recovering, solid_active, arc_stopped, right_sign_armed;
    uint8_t curve_sign_streak, sign_clear_white_ticks;
    enum { ALIGN_TRACK, ALIGN_PROBE, ALIGN_RECENTER } align;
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
    if (state == TRK_CURVE_DASH && mission.state != TRK_CROSS_CURVE_GAP) {
        mission.curve_sign_streak = 0U;
        mission.arc_stopped = mission.solid_active = false;
    }
    mission.gliding = false;
    mission.state = state;
    mission.task = (TaskReader){0};
    mission.bars = SEEK_FIRST;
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

static bool is_plain_center(uint8_t mask)
{
    return mask == 2U || mask == 4U || mask == 6U;
}

static bool was_centered(void)
{
    return is_plain_center(mission.last_mask);
}

static MissionOutput wheel_targets(float left, float right)
{
    return (MissionOutput){.drive = MISSION_WHEELS, .wheels = {.left = left, .right = right}};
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

// 距离从右扫起点算。扫完后保持等速，直到碰线或触及本阶段硬上限。
static MissionOutput probe(float cm)
{
    if (cm < LAUNCH_SWEEP_R_CM) return wheel_targets(LAUNCH_PROBE_OUTER_PPS, LAUNCH_PROBE_INNER_PPS);
    if (cm < LAUNCH_SWEEP_R_CM + LAUNCH_SWEEP_L_CM)
        return wheel_targets(LAUNCH_PROBE_INNER_PPS, LAUNCH_PROBE_OUTER_PPS);
    return wheel_targets(LAUNCH_WHITE_PPS, LAUNCH_WHITE_PPS);
}

static MissionOutput launch_white(const MissionSample *sample)
{
    begin_glide(sample);
    const float cm = distance_from(sample, mission.glide_l, mission.glide_r);
    if (cm >= LAUNCH_WHITE_MAX_CM || HAL_GetTick() - mission.glide_start_ms >= LAUNCH_WHITE_MAX_MS)
        return fault();
    if (cm < LAUNCH_STRAIGHT_CM)
        return synced_straight(sample, LAUNCH_WHITE_PPS, mission.glide_l, mission.glide_r);
    return probe(cm - LAUNCH_STRAIGHT_CM);
}

static MissionOutput step_motion(const MissionSample *sample)
{
    const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    if (MOTION_IsActive()) return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    if (MOTION_GetResult() != MOTION_LINE) return fault();

    if (mission.recovering) {
        // 从路线行程里扣掉救车时实际转过的两轮脉冲。
        const uint32_t left = sample->left - mission.recovery_l;
        const uint32_t right = sample->right - mission.recovery_r;
        mission.mark_l += left;
        mission.mark_r += right;
        mission.recovering = false;
        mission.white_ticks = 0U;
    } else {
        // 弧形缺口计入总里程，连续实线从捕回当拍重新起算。
        mission.solid_active = true;
        mission.solid_l = sample->left;
        mission.solid_r = sample->right;
        transition(TRK_CURVE_DASH);
    }
    return reacquire(sample);
}

static MissionOutput track_or_recover(const MissionSample *sample)
{
    if (sample->mask == 0U && (was_centered() || mission.gliding))
        return white_straight(sample, CENTER_WHITE_PPS);
    const bool has_side = mission.last_mask != 0U && mission.last_mask != 15U &&
        (side_pattern(mission.last_mask) || fabsf(mission.last_valid_error) >= 2.0f);
    if (mission.white_ticks == LINE_LOST_TICKS && has_side) {
        if (!MOTION_StartTurn(mission.last_valid_error > 0.0f, CORNER_MAX_DEG,
                              false, true, CORNER_MIN_BLIND_DEG)) return fault();
        mission.recovery_l = sample->left;
        mission.recovery_r = sample->right;
        mission.recovering = true;
        return step_motion(sample);
    }
    return mission.white_ticks >= UNEXPECTED_WHITE_TICKS ? fault() : track(false);
}

static MissionOutput equal_speed(float pps)
{
    return wheel_targets(pps, pps);
}

static MissionOutput read_task(const MissionSample *sample)
{
    TaskReader *task = &mission.task;
    const bool center = (sample->mask & 0x06U) != 0U;
    const uint8_t mask = sample->mask;
    const bool on_bar = (mask & ((mask >> 2) | (mask >> 3))) != 0U;
    const float cm = distance_from(sample, mission.mark_l, mission.mark_r);
    const uint8_t col = task->completed;
    if (col == 1U && !task->on_bar && HAL_GetTick() - task->col1_end_ms >= CENTER_WHITE_MAX_MS)
        return fault();
    if ((col != 0U || task->on_bar) && cm > TASK_CODE_WINDOW_CM + TASK_CODE_MARGIN_CM)
        return fault();

    task->ticks += sample->periods;
    if (col < 2U) {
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
                task->edge_cm = cm;
            }
            ++task->streak;
        }
        // 候选存在时按首拍位置裁决，允许确认拍越过起始窗。
        if (!task->on_bar) {
            const float start_cm = task->streak ? task->edge_cm : cm;
            if (start_cm > (col == 0U ? TASK_SEARCH_MAX_CM : TASK_CODE_WINDOW_CM))
                return fault();
        }
        if (task->streak >= TASK_STRIPE_TICKS) {
            if (on_bar) {
                task->bar_l = task->edge_l;
                task->bar_r = task->edge_r;
                task->bar_ticks = task->edge_ticks;
                if (col == 0U) {
                    mission.mark_l = task->edge_l;
                    mission.mark_r = task->edge_r;
                }
            } else {
                task->width_pulses[col] = (task->edge_l - task->bar_l) +
                                          (task->edge_r - task->bar_r);
                task->width_ticks[col] = task->edge_ticks - task->bar_ticks;
                if (task->width_pulses[col] == 0U) return fault();
                if (col == 0U) {
                    task->col1_end_ms = HAL_GetTick();
                } else {
                    task->bar2_end_l = task->edge_l;
                    task->bar2_end_r = task->edge_r;
                    task->bar2_end_ms = task->edge_ms;
                }
                ++task->completed;
                if (task->completed == 1U && cm > TASK_CODE_WINDOW_CM) return fault();
            }
            task->on_bar = on_bar;
            task->streak = 0U;
        }
    } else {
        if (mask != 0U && (!center || on_bar)) task->off_center_exit = true;
        task->streak = on_bar ? task->streak + 1U : 0U;
        if (task->streak >= TASK_STRIPE_TICKS) return fault();
    }
    const bool searching = task->completed == 0U && !task->on_bar && task->streak == 0U;
    const bool clean_white = task->completed == 2U && !task->off_center_exit && mask == 0U;
    const bool between_bars = task->completed == 1U && !task->on_bar && task->streak == 0U && mask == 0U;
    if (between_bars) return white_straight(sample, TASK_STRIPE_PPS);
    if (!searching && !clean_white && mission.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
    if (clean_white) {
        if (HAL_GetTick() - task->bar2_end_ms >= CENTER_WHITE_MAX_MS) return fault();
        if (distance_from(sample, task->bar2_end_l, task->bar2_end_r) < TASK_CLEAR_WHITE_CM)
            return synced_straight(sample, TASK_STRIPE_PPS, task->bar2_end_l, task->bar2_end_r);
    }
    if (task->completed == 2U && ((center && !on_bar) || clean_white)) {
        const bool first_thicker = task->width_pulses[0] == task->width_pulses[1]
            ? task->width_ticks[0] >= task->width_ticks[1]
            : task->width_pulses[0] > task->width_pulses[1];
        saved_task_code = first_thicker ? 1 : 2;
        BT_TaskCode((uint8_t)saved_task_code);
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
    if (searching) {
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
    mission.turn_streak = mission.curve_sign_streak ? mission.curve_sign_streak : (sample->mask == 15U);
    return reacquire(sample);
}

static MissionOutput follow_curve(const MissionSample *sample, float total_cm)
{
    const float angle = curve_turned_deg(sample);
    // 两个状态共用同一次采样；捕线或切段的那拍也参与识标。
    const bool sign = angle >= CURVE_SIGN_ARM_DEG && total_cm >= CURVE_DASH_MIN_TOTAL_CM &&
                      sample->mask == 15U;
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
        if (total_cm >= TASK_TO_CURVE_CM && mission.white_ticks >= LINE_LOST_TICKS) {
            if (!MOTION_StartArc(CURVE_DASH_TURN_RIGHT, CURVE_DASH_RADIUS_CM, CURVE_DASH_GAP_MAX_DEG,
                                 CURVE_DASH_OUTER_PPS, true, CURVE_DASH_BLIND_DEG)) return fault();
            transition(TRK_CROSS_CURVE_GAP);
            return step_motion(sample);
        }
        if (mission.gliding || was_centered()) return white_straight(sample, CENTER_WHITE_PPS);
        return mission.white_ticks >= UNEXPECTED_WHITE_TICKS ? fault() : track(false);
    }
    if (!mission.solid_active) {
        mission.solid_l = sample->left;
        mission.solid_r = sample->right;
        mission.solid_active = true;
    }
    if (mission.arc_stopped || (angle >= CURVE_SIGN_ARM_DEG &&
        distance_from(sample, mission.solid_l, mission.solid_r) >= CURVE_DASH_EXIT_SOLID_CM))
        return enter_right_sign(sample);
    return track(false);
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
    if (!MOTION_StartTurn(plan->right, CORNER_90_MAX_DEG, false, true, CORNER_90_MIN_BLIND_DEG))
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
    // 若标志跨过里程门槛，仍等重新看到中心线再开放直角检测。
    if (within_clear && sign_pattern) mission.sign_center_seen = false;
    if (within_clear || mask != 0U) mission.sign_clear_white_ticks = 0U;
    else if (mission.sign_clear_white_ticks < LINE_LOST_TICKS) ++mission.sign_clear_white_ticks;
    if (is_plain_center(mask) || mission.sign_clear_white_ticks >= LINE_LOST_TICKS)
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
    if (corner_armed && mission.white_ticks >= LINE_LOST_TICKS && mission.corner_candidate)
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
    if (mask == 0U) return white_straight(sample, SIGN_CLEAR_PPS);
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
        const bool sign = armed && sample->mask == 15U;
        if (turn_confirmed(sign, TURN_SIGN_TICKS)) {
            return begin_settle((MissionState)(plan->first + TURN_SETTLE));
        }
        return sign ? equal_speed(SIGN_CLEAR_PPS) : track_or_recover(sample);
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
    const bool black = sample->mask == 15U;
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
        // 环岛只用中间两路确认回线。全黑可能是横带，不作为中央实线。
        mask = mask == 15U ? 0U : mask & 0x06U;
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
    if (mission.align == ALIGN_TRACK && cm >= ISLAND_ALIGN_PROBE_CM && sample->mask == 0U) {
        mission.align = ALIGN_PROBE;
        mission.align_ref_l = sample->left;
        mission.align_ref_r = sample->right;
    }
    if (mission.align == ALIGN_PROBE) {
        if (sample->mask == 0U)
            return probe(distance_from(sample, mission.align_ref_l, mission.align_ref_r));
        mission.align = ALIGN_RECENTER;
        mission.align_ref_l = sample->left;
        mission.align_ref_r = sample->right;
        return reacquire(sample);
    }
    const bool aligned = mission.align == ALIGN_RECENTER
        ? distance_from(sample, mission.align_ref_l, mission.align_ref_r) >= ISLAND_ALIGN_RECENTER_CM
        : cm >= ISLAND_MID_ALIGN_CM;
    if (aligned && is_plain_center(sample->mask)) return start_ring(plan, sample, SECOND_RING);
    if (sample->mask == 0U) return white_straight(sample, SIGN_CLEAR_PPS);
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
        if (sample->mask == 15U || (sample->mask == 0U &&
            (mission.bars == LEAVE_FIRST || mission.bars == SEEK_SECOND)))
            return equal_speed(DOUBLE_LINE_PPS);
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
        const bool stripe = cm >= FINISH_MIN_CM && sample->mask == 15U;
        if (turn_confirmed(stripe, ZEBRA_ENTRY_TICKS))
            return start_distance(sample, TRK_CROSS_FINISH, FINISH_CROSS_CM, FINISH_CROSS_PPS);
        return stripe ? equal_speed(FINISH_CROSS_PPS) : track_or_recover(sample);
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
    if (regained && out.drive == MISSION_TRACK) out.reset_steering = true;
    return out;
}
