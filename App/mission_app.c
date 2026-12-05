#include "mission_app.h"
#include "bt_app.h"
#include "main.h"
#include "sys_app.h"

#include <math.h>

typedef struct {
    bool black;           // 消抖后的状态
    uint8_t streak;       // 连续与已确认状态不同的采样数
    uint8_t hits;
} StripeSensor;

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
    MissionState state;
    bool needs_origin;
    uint32_t mark_l, mark_r;
    uint32_t dash_l, dash_r;
    uint32_t recovery_l, recovery_r;
    uint32_t solid_l, solid_r;
    bool recovering, solid_active, task_started, task_held;
    uint32_t settle_started_ms, quiet_since_ms;
    bool sign_center_seen, sign_holding_straight, corner_candidate;
    uint8_t turn_streak;
    uint8_t dash_count, curve_gaps, white_ticks, last_mask;
    float last_valid_error;
    StripeSensor stripe_left, stripe_right;
} mission;

static MissionState next_start = TRK_START_TO_DASH;
static const MissionOutput stopped = {.drive = MISSION_BRAKE};

static void transition(MissionState state)
{
    mission.state = state;
    mission.bars = SEEK_FIRST;
    mission.white_ticks = 0U;
    mission.last_mask = 0U;
    mission.corner_candidate = false;
    mission.turn_streak = 0U;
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
    mission.recovering = mission.solid_active = mission.task_started = mission.task_held = false;
    mission.dash_count = mission.curve_gaps = 0U;
    mission.stripe_left = (StripeSensor){0};
    mission.stripe_right = (StripeSensor){0};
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

static bool was_centered(void)
{
    return mission.last_mask != 0U && mission.last_mask != 15U &&
           !side_pattern(mission.last_mask) && fabsf(mission.last_valid_error) <= 1.0f;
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
        mission.dash_l += left;
        mission.dash_r += right;
        mission.recovering = false;
        mission.white_ticks = 0U;
    } else if (mission.state == TRK_CROSS_DASH) {
        if (++mission.dash_count == 2U) {
            mark(sample);
            transition(TRK_S_CURVE);
        } else {
            mission.dash_l = sample->left;
            mission.dash_r = sample->right;
            transition(TRK_START_TO_DASH);
        }
    } else {
        // 弧形缺口计入总里程，连续实线从捕回当拍重新起算。
        if (mission.curve_gaps < UINT8_MAX) ++mission.curve_gaps;
        mission.solid_active = true;
        mission.solid_l = sample->left;
        mission.solid_r = sample->right;
        transition(TRK_CURVE_DASH);
    }
    return reacquire(sample);
}

static MissionOutput track_or_recover(const MissionSample *sample)
{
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

static bool stripe_rise(StripeSensor *sensor, bool black)
{
    if (sensor->black == black) {
        sensor->streak = 0U;
        return false;
    }
    if (++sensor->streak < TASK_STRIPE_TICKS) return false;
    sensor->streak = 0U;
    sensor->black = black;
    if (black && sensor->hits < UINT8_MAX) ++sensor->hits;
    return black;
}

static MissionOutput read_task(const MissionSample *sample)
{
    const bool left_black = (sample->mask & 0x01U) != 0U;
    const bool right_black = (sample->mask & 0x08U) != 0U;
    const bool left_rise = stripe_rise(&mission.stripe_left, left_black);
    const bool right_rise = stripe_rise(&mission.stripe_right, right_black);
    if (!mission.task_started && (left_rise || right_rise)) {
        mark(sample);
        mission.task_started = true;
    }
    const float cm = distance_from(sample, mission.mark_l, mission.mark_r);
    if (mission.white_ticks >= UNEXPECTED_WHITE_TICKS ||
        (!mission.task_started && cm >= TASK_SEARCH_MAX_CM)) return fault();

    const bool lock_straight = left_black || right_black ||
                               mission.stripe_left.black || mission.stripe_right.black;
    if (mission.task_started && cm >= TASK_CODE_WINDOW_CM && !lock_straight &&
        (sample->mask & 0x06U) != 0U) {
        const uint8_t left = mission.stripe_left.hits, right = mission.stripe_right.hits;
        if (left < 2U && right < 2U) return fault();
        saved_task_code = (left >= 3U && right >= 3U) ? 2 : 1;
        BT_TaskCode((uint8_t)saved_task_code);
        mark(sample);
        transition(TRK_CURVE_DASH);
        return reacquire(sample);
    }
    if (mission.task_started && cm >= TASK_CODE_WINDOW_CM + TASK_CODE_MARGIN_CM) return fault();
    if (lock_straight) {
        mission.task_held = true;
        return (MissionOutput){.drive = MISSION_WHEELS,
                               .wheels = {.left = TASK_STRIPE_PPS, .right = TASK_STRIPE_PPS}};
    }
    const bool reset = mission.task_held && (sample->mask & 0x06U) != 0U;
    if (reset) mission.task_held = false;
    return track(reset);
}

static MissionOutput follow_curve(const MissionSample *sample, float total_cm)
{
    if (sample->mask == 0U) {
        mission.solid_active = false;
        if (total_cm >= TASK_TO_CURVE_CM && mission.white_ticks >= LINE_LOST_TICKS) {
            if (!MOTION_StartArc(CURVE_DASH_TURN_RIGHT, CURVE_DASH_RADIUS_CM, CURVE_DASH_GAP_MAX_DEG,
                                 CURVE_DASH_OUTER_PPS, true, CURVE_DASH_BLIND_DEG)) return fault();
            transition(TRK_CROSS_CURVE_GAP);
            return step_motion(sample);
        }
        if (mission.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
    } else {
        if (!mission.solid_active) {
            mission.solid_l = sample->left;
            mission.solid_r = sample->right;
            mission.solid_active = true;
        }
        if (mission.curve_gaps >= CURVE_DASH_MIN_GAPS && total_cm >= CURVE_DASH_MIN_TOTAL_CM &&
            distance_from(sample, mission.solid_l, mission.solid_r) >= CURVE_DASH_EXIT_SOLID_CM) {
            mark(sample);
            transition(TRK_RIGHT_FIND_SIGN);
            return reacquire(sample);
        }
    }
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

static MissionOutput equal_speed(float pps)
{
    return (MissionOutput){.drive = MISSION_WHEELS, .wheels = {.left = pps, .right = pps}};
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
    if ((mask & 0x06U) != 0U && was_centered()) mission.sign_center_seen = true;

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
    if (mission.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
    if (mission.sign_holding_straight && sample->mask == 0U) return equal_speed(SIGN_CLEAR_PPS);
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
        const bool sign = cm >= plan->sign_min_cm && sample->mask == 15U;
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

static MissionOutput follow_island(const IslandPlan *plan, const MissionSample *sample, float cm)
{
    const IslandPhase phase = (IslandPhase)(mission.state - plan->find);
    if (phase == FIND_BARS) {
        if (cm < plan->min_cm) return track_or_recover(sample);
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
    if (phase == ALIGN_RINGS) {
        if (cm >= ISLAND_MID_ALIGN_CM && (sample->mask & 6U) && sample->mask != 15U)
            return start_ring(plan, sample, SECOND_RING);
        return track_or_recover(sample);
    }
    const MissionOutput out = motion_wheels(sample);
    if (MOTION_IsActive()) return out;
    if (phase == ENTER_ISLAND)
        return MOTION_GetResult() == MOTION_DONE ? start_ring(plan, sample, FIRST_RING) : fault();
    // 两环均须实际捕回中央实线。仅编码器到角度上限时停车报错。
    if (MOTION_GetResult() != MOTION_LINE) return fault();
    if (phase == FIRST_RING && ISLAND_MID_ALIGN_CM <= 0.0f)
        return start_ring(plan, sample, SECOND_RING);
    mark(sample);
    transition(phase == FIRST_RING ? (MissionState)(plan->find + ALIGN_RINGS) : plan->next);
    return reacquire(sample);
}

MissionOutput MISSION_UpdateAuto1(const MissionSample *sample)
{
    if (mission.state == TRK_INACTIVE || mission.state == TRK_DONE ||
        mission.state == TRK_FAULT) return stopped;
    if (mission.recovering || mission.state == TRK_CROSS_DASH ||
        mission.state == TRK_CROSS_CURVE_GAP) return step_motion(sample);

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
        mission.stripe_left.streak = mission.stripe_right.streak = 0U;
    }
    mission.white_ticks = sample->mask == 0U ? mission.white_ticks + 1U : 0U;
    observe_line(sample);
    const float cm = distance_from(sample, mission.mark_l, mission.mark_r);

    switch (mission.state) {
    case TRK_START_TO_DASH:
        if (mission.white_ticks >= LINE_LOST_TICKS && was_centered() &&
            cm >= START_MIN_DASH_CM && (mission.dash_count == 0U ||
            distance_from(sample, mission.dash_l, mission.dash_r) >= DASH_REARM_CM)) {
            const uint32_t goal = (uint32_t)ceilf(DASH_MAX_CM * WHEEL_PULSES_PER_CM);
            const uint32_t blind = (uint32_t)ceilf(DASH_BLIND_CM * WHEEL_PULSES_PER_CM);
            if (!MOTION_StartStraight(DASH_STRAIGHT_PPS, goal, true, blind)) return fault();
            transition(TRK_CROSS_DASH);
            return step_motion(sample);
        }
        return track_or_recover(sample);
    case TRK_S_CURVE:
        if (cm >= S_CURVE_MIN_CM && sample->mask != 0U) {
            mark(sample);
            transition(TRK_TASK_CODE);
            return read_task(sample);
        }
        return track_or_recover(sample);
    case TRK_TASK_CODE:
        return read_task(sample);
    case TRK_CURVE_DASH:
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
