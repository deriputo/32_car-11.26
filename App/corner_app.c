#include <stddef.h>
#include "mission_internal.h"
#include "main.h"
#include <math.h>

const TurnPlan turn_plans[] = {
    {TRK_RIGHT_FIND_SIGN, TRK_LEFT1_FIND_SIGN, RIGHT_SIGN_AFTER_CURVE_CM, CORNER_90_PIVOT_PPS, true, PIVOT_STANDARD_PPS},
    {TRK_LEFT1_FIND_SIGN, TRK_LEFT2_FIND_SIGN, LEFT1_SIGN_AFTER_TURN_CM, CORNER_90_PIVOT_PPS, false, PIVOT_STANDARD_PPS},
    {TRK_LEFT2_FIND_SIGN, TRK_ISLAND1_FIND, LEFT2_SIGN_AFTER_TURN_CM, LEFT2_CORNER_PIVOT_PPS, false, PIVOT_LEFT2_PPS},
};

bool sign_confirmed(bool armed, uint8_t mask)
{
    const unsigned bits = armed ? ((mission.sign_history << 1) | is_bar_mask(mask)) & 7U : 0U;
    mission.sign_history = (uint8_t)bits;
    return (bits & 1U) + ((bits >> 1) & 1U) + (bits >> 2) >= TURN_SIGN_TICKS;
}

static void turn_transition(const TurnPlan *plan, TurnPhase phase)
{
    transition((MissionState)(plan->first + phase));
}

static MissionOutput step_pivot(const TurnPlan *plan, const MissionSample *sample)
{
    MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    const uint32_t pulses = plan->right ? sample->left - mission.mark_l : sample->right - mission.mark_r;
    mission.angle = pulses * 57.2957795f / (WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
    if (MOTION_IsActive()) {
        if (mission.angle >= PIVOT_BRAKE_DEG && sample->mask == (plan->right ? 8U : 1U))
            mission.corner.pivot_edge = true;
        float speed = plan->pivot_pps;
        if (mission.corner.pivot_edge) speed = plan->speeds.edge;
        else if (mission.angle >= PIVOT_FINAL_DEG) speed = plan->speeds.final_pps;
        else if (mission.angle >= PIVOT_MID_DEG) speed = plan->speeds.middle;
        else if (mission.angle >= PIVOT_BRAKE_DEG) speed = plan->speeds.brake;
        if (plan->right) wheels.left = speed;
        else wheels.right = speed;
        return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    }
    if (MOTION_GetResult() != MOTION_LINE) return fault();

    mark(sample);
    transition(plan->next);
    mission.damping = true;
    mission.damp_start = HAL_GetTick();
    return reacquire(sample);
}

MissionOutput start_pivot(const TurnPlan *plan, const MissionSample *sample)
{
    if (!MOTION_StartPivot(plan->right, CORNER_90_MAX_DEG, plan->pivot_pps,
                           true, CORNER_90_MIN_BLIND_DEG))
        return fault();
    mark(sample);
    turn_transition(plan, TURN_PIVOT);
    return step_pivot(plan, sample);
}

// 亮灯后先穿越遮半线，只允许双轮前进。
static MissionOutput depart_right(const MissionSample *sample, float cm, bool sign_pattern)
{
    const uint8_t mask = sample->mask;
    const float base = RIGHT_DEPART_PPS;
    mission.turn_streak = mission.line.white_ticks = 0;
    mission.corner.sign_holding_straight = true;
    if (cm < RIGHT_SYNC_CM || sample->periods != 1 || mask != mission.corner.launch_prev)
        mission.corner.launch_outer = 0;
    mission.corner.launch_prev = mask;
    if (!mask) {
        const MissionOutput guard = white_straight(sample, SIGN_CLEAR_PPS);
        if (guard.drive == MISSION_BRAKE) return guard;
    }
    if (cm < RIGHT_SYNC_CM || !mask || sign_pattern) {
        MissionOutput out = synced_straight(sample, SIGN_CLEAR_PPS, mission.mark_l, mission.mark_r);
        const float low = SIGN_CLEAR_PPS - RIGHT_SYNC_TRIM_PPS;
        const float high = SIGN_CLEAR_PPS + RIGHT_SYNC_TRIM_PPS;
        out.wheels.left = fminf(high, fmaxf(low, out.wheels.left));
        out.wheels.right = fminf(high, fmaxf(low, out.wheels.right));
        return out;
    }
    if (mask == 6) {
        mission.exit_bias = 0;
        return equal_speed(base);
    }
    if (mask == 4 || mask == 2) {
        const float delta = mask == 4 ? RIGHT_CENTER_TRIM_PPS : -RIGHT_CENTER_TRIM_PPS;
        return wheel_targets(base + delta, base - delta);
    }
    if (mask == 8 || mask == 1) {
        if (mission.corner.launch_outer < RIGHT_OUTER_TICKS) ++mission.corner.launch_outer;
        if (cm < SIGN_CLEAR_CM && mission.corner.launch_outer < RIGHT_OUTER_TICKS) {
            const int bias = mission.exit_bias == (mask == 8 ? 1 : -1) ? mission.exit_bias : 0;
            return wheel_targets(base + bias, base - bias);
        }
        return mask == 8 ? wheel_targets(RIGHT_OUTER_FAST_PPS, RIGHT_OUTER_INNER_PPS)
                         : wheel_targets(RIGHT_OUTER_INNER_PPS, RIGHT_OUTER_FAST_PPS);
    }
    return equal_speed(base);
}

// 只按最后一拍黑线的位置授权兜底，白区内的行程不能解锁右转。
static void qualify_right(const MissionSample *sample, float cm, bool pattern)
{
    CornerContext *corner = &mission.corner;
    const uint8_t mask = sample->mask;
    if (sample->periods != 1 && corner->gate == RIGHT_READY) corner->gate = RIGHT_WAIT;
    if (!is_plain_center(mask) || sample->periods != 1) corner->right_center = 0;
    else if (corner->right_center < RIGHT_CENTER_TICKS &&
             ++corner->right_center == RIGHT_CENTER_TICKS) corner->gate = RIGHT_WAIT;
    if (!mask || corner->gate == RIGHT_RELOCK) return;
    const bool toward = mask == 8 || mask == 4 || pattern || (cm >= RIGHT_LATE_CM && mask == 6);
    corner->gate = toward ? RIGHT_READY : RIGHT_WAIT;
}

static MissionOutput find_corner(const TurnPlan *plan, const MissionSample *sample, float cm)
{
    const uint8_t wide = plan->right ? RIGHT_90_MASK_WIDE : LEFT_90_MASK_WIDE;
    const uint8_t narrow = plan->right ? RIGHT_90_MASK_NARROW : LEFT_90_MASK_NARROW;
    const uint8_t mask = sample->mask;
    const bool corner_pattern = mask == wide || mask == narrow;
    // 单外侧探头可能仍压着中心线，交给循迹 PID 纠偏。
    const bool sign_pattern = is_bar_mask(mask) || side_pattern(mask);
    const bool within_clear = cm < SIGN_CLEAR_CM;
    const bool last_outer = mission.line.last_mask == 0x01U || mission.line.last_mask == 0x08U;
    const bool last_opposite_outer = mission.line.last_mask == (plan->right ? 0x01U : 0x08U);
    if (plan->right && cm < RIGHT_FALLBACK_CM) return depart_right(sample, cm, sign_pattern);
    if (within_clear) {
        mission.turn_streak = 0U;
        if (sign_pattern) {
            mission.corner.sign_holding_straight = true;
            return equal_speed(SIGN_CLEAR_PPS);
        }
        if (mask == 0U) {
            if (last_outer) return track_or_recover(sample);
            return white_straight(sample, SIGN_CLEAR_PPS);
        }
        const bool reset = mission.corner.sign_holding_straight;
        mission.corner.sign_holding_straight = false;
        return track(reset);
    }

    if (plan->right) qualify_right(sample, cm, corner_pattern);
    if (mask != 0U) mission.corner.corner_seen_line = true;
    if (turn_confirmed(corner_pattern, CORNER_90_TICKS)) {
        if (CORNER_90_ADVANCE_CM <= 0.0f) return start_pivot(plan, sample);
        const uint32_t goal = (uint32_t)ceilf(CORNER_90_ADVANCE_CM * WHEEL_PULSES_PER_CM);
        if (!MOTION_StartStraight(CORNER_90_ADVANCE_PPS, goal, false, 0U)) return fault();
        turn_transition(plan, TURN_ADVANCE);
        const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
        return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    }
    if (corner_pattern) {
        mission.corner.sign_holding_straight = true;
        return equal_speed(CORNER_90_ADVANCE_PPS);
    }
    if (mask == 0U) {
        if (last_opposite_outer) return track_or_recover(sample);
        if (!mission.corner.corner_seen_line) return white_straight(sample, SIGN_CLEAR_PPS);
        if (plan->right && mission.corner.gate != RIGHT_READY) {
            if (mission.line.last_mask == 15) return white_straight(sample, SIGN_CLEAR_PPS);
            return track_or_recover(sample);
        }
        if (mission.line.white_ticks >= CORNER_LOST_WHITE_TICKS) return start_pivot(plan, sample);
        return track(false);
    }
    const bool reset = mission.corner.sign_holding_straight;
    mission.corner.sign_holding_straight = false;
    return track(reset);
}

MissionOutput follow_turn(const MissionSample *sample, float cm)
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
        if (sign_confirmed(armed, sample->mask)) {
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
        turn_transition(plan, TURN_FIND_CORNER);
        mission.corner.sign_holding_straight = true;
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
