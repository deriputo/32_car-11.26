#include "mission_app.h"
#include "bt_app.h"
#include "led_app.h"
#include "main.h"
#include "motor_app.h"
#include "sys_app.h"

#include <math.h>

static struct {
    MissionState state;
    uint32_t mark_l, mark_r;
    uint32_t stopped_ms, quiet_ms;
    unsigned streak, white_ticks;
    uint8_t gap_count, stripes;
    bool needs_origin, on_stripe, first_island_right;
} mission;

static void transition(MissionState state)
{
    mission.state = state;
    mission.streak = 0U;
    mission.white_ticks = 0U;
    if (state >= AUTO2_INACTIVE) {
        BT_Auto2Stage((uint8_t)(state - AUTO2_INACTIVE));
    } else {
        BT_Auto1Stage((uint8_t)state);
    }
}

void MISSION_StartAuto1(void)
{
    saved_task_code = 0;
    mission.gap_count = 0U;
    mission.stripes = 0U;
    mission.on_stripe = false;
    mission.needs_origin = true;
    transition(AUTO1_TRACK_TO_GAPS);
}

void MISSION_CancelAuto1(void)
{
    if (mission.state != AUTO1_INACTIVE) {
        MOTION_Abort();
        transition(AUTO1_INACTIVE);
    }
}

static void mark(const MissionSample *sample)
{
    mission.mark_l = sample->left;
    mission.mark_r = sample->right;
}

static float travelled(const MissionSample *sample)
{
    // 无符号减法允许编码器总计数回绕。
    float left = (uint32_t)(sample->left - mission.mark_l);
    float right = (uint32_t)(sample->right - mission.mark_r);
    return (left + right) / (2.0f * WHEEL_PULSES_PER_CM);
}

static bool confirmed(bool condition, unsigned ticks)
{
    mission.streak = condition ? mission.streak + 1U : 0U;
    return mission.streak >= ticks;
}

static MissionOutput fault(void)
{
    MOTION_Abort();
    motor_break();
    LED_SetPattern(LED_OFF);
    if (mission.state >= AUTO2_INACTIVE) {
        transition(AUTO2_FAULT);
        BT_Auto2Status("FAULT");
    } else {
        transition(AUTO1_FAULT);
        BT_Auto1Status("FAULT");
    }
    return (MissionOutput){.drive = MISSION_BRAKE};
}

void MISSION_StartAuto2(void)
{
    const int code = saved_task_code;
    mission.needs_origin = true;
    mission.first_island_right = code == 1; // 左岛顺时针，车辆向右画圆。
    if (code != 1 && code != 2) {
        mission.state = AUTO2_TRACK_TO_G4;
        (void)fault();
        return;
    }
    transition(AUTO2_TRACK_TO_G4);
}

void MISSION_CancelAuto2(void)
{
    if (mission.state != AUTO2_INACTIVE) {
        MOTION_Abort();
        transition(AUTO2_INACTIVE);
    }
}

static MissionOutput track(bool reset_steering)
{
    return (MissionOutput){.drive = MISSION_TRACK, .reset_steering = reset_steering};
}

static MissionOutput settle(MissionState state)
{
    motor_break();
    mission.stopped_ms = HAL_GetTick();
    mission.quiet_ms = mission.stopped_ms;
    transition(state);
    return (MissionOutput){.drive = MISSION_BRAKE};
}

static bool begin_straight(MissionState state, float cm, float speed, bool capture, float blind_cm)
{
    if (!(cm > 0.0f && blind_cm >= 0.0f && blind_cm <= cm)) return false;
    const uint32_t goal = (uint32_t)ceilf(cm * WHEEL_PULSES_PER_CM);
    const uint32_t blind = (uint32_t)ceilf(blind_cm * WHEEL_PULSES_PER_CM);
    if (!goal || !MOTION_StartStraight(speed, goal, capture, blind)) return false;
    transition(state);
    return true;
}

static bool start_island(bool first)
{
    const bool right = first ? mission.first_island_right : !mission.first_island_right;
    if (!MOTION_StartArc(right, right ? ISLAND_LEFT_RADIUS_CM : ISLAND_RIGHT_RADIUS_CM,
                        right ? ISLAND_LEFT_DEG : ISLAND_RIGHT_DEG,
                        ISLAND_OUTER_PPS, false, 0.0f)) return false;
    transition(first ? AUTO2_ISLAND_FIRST : AUTO2_ISLAND_SECOND);
    return true;
}

static MissionOutput step_motion(const MissionSample *sample)
{
    const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    if (MOTION_IsActive()) {
        return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    }

    const MotionResult result = MOTION_GetResult();
    const bool caught = result == MOTION_LINE;
    if (!caught && result != MOTION_DONE) return fault();

    switch (mission.state) {
    case AUTO1_CROSS_G1:
    case AUTO1_CROSS_G2:
        if (!caught) return fault(); // 盲走上限不是通过断口的凭据。
        ++mission.gap_count;
        mark(sample);
        transition(mission.gap_count == 2U ? AUTO1_TASK_CODE : AUTO1_TRACK_TO_GAPS);
        return track(true);
    case AUTO1_CROSS_G3:
        if (!caught) return fault();
        mark(sample);
        transition(AUTO1_FIND_RIGHT_90);
        return track(true);
    case AUTO1_ADVANCE_RIGHT:
        return settle(AUTO1_SETTLE_RIGHT);
    case AUTO1_TURN_RIGHT_90:
        LED_SetPattern(LED_OFF);
        mark(sample);
        transition(AUTO1_FIND_BOX_A);
        return caught ? track(true) : (MissionOutput){.drive = MISSION_BRAKE, .reset_steering = true};
    case AUTO1_ENTER_BOX_A:
        return settle(AUTO1_SETTLE_BOX_A);
    case AUTO2_CROSS_G4:
    case AUTO2_TURN_LEFT_90:
    case AUTO2_ISLAND_EXIT:
    case AUTO2_CROSS_G5:
        if (!caught) return fault();
        mark(sample);
        switch (mission.state) {
        case AUTO2_CROSS_G4: transition(AUTO2_FIND_LEFT_90); break;
        case AUTO2_TURN_LEFT_90:
            LED_SetPattern(LED_OFF);
            transition(AUTO2_TRACK_TO_E);
            break;
        case AUTO2_ISLAND_EXIT: transition(AUTO2_TRACK_TO_G5); break;
        default: transition(AUTO2_FIND_FINISH); break;
        }
        return track(true);
    case AUTO2_ADVANCE_LEFT:
        return settle(AUTO2_SETTLE_LEFT);
    case AUTO2_ISLAND_ENTER:
        if (!start_island(true)) return fault();
        break;
    case AUTO2_ISLAND_FIRST:
        if (ISLAND_BRIDGE_CM > 0.0f) {
            if (!begin_straight(AUTO2_ISLAND_BRIDGE, ISLAND_BRIDGE_CM, ISLAND_ENTRY_PPS,
                                false, 0.0f)) return fault();
        } else if (!start_island(false)) return fault();
        break;
    case AUTO2_ISLAND_BRIDGE:
        if (!start_island(false)) return fault();
        break;
    case AUTO2_ISLAND_SECOND:
        if (!begin_straight(AUTO2_ISLAND_EXIT, ISLAND_EXIT_MAX_CM, ISLAND_EXIT_PPS,
                            true, ISLAND_EXIT_BLIND_CM)) return fault();
        break;
    case AUTO2_ENTER_FINISH:
        return settle(AUTO2_SETTLE_BEFORE_SPIN);
    case AUTO2_SPIN_180:
        if (!caught) return fault();
        return settle(AUTO2_SETTLE_AFTER_SPIN);
    default:
        return fault();
    }

    // 定距动作已制动。下一个采样以新计数为起点执行新的原语。
    return (MissionOutput){.drive = MISSION_BRAKE};
}

static MissionOutput start_straight(const MissionSample *sample, MissionState state,
                                    float cm, float speed, bool capture)
{
    if (!begin_straight(state, cm, speed, capture, capture ? G12_BLIND_MIN_CM : 0.0f))
        return fault();
    return step_motion(sample);
}

static MissionOutput straight_target(float speed)
{
    return (MissionOutput){.drive = MISSION_WHEELS, .wheels = {.left = speed, .right = speed}};
}

static MissionOutput listen_for_task(const MissionSample *sample)
{
    if (mission.stripes == 0U && travelled(sample) < TASK_AFTER_G2_CM) return track(false);

    const bool over_stripe = sample->detected >= 3U;
    if (mission.on_stripe) {
        if (confirmed(!over_stripe, TASK_STRIPE_TICKS)) {
            mission.on_stripe = false;
            mission.streak = 0U;
            if (++mission.stripes == 1U) mark(sample);
        }
    } else {
        // 窗口从第一条后沿起算。第二条须在窗口内开始出现。
        const bool within_window = mission.stripes == 0U || travelled(sample) <= TASK_CODE_WINDOW_CM;
        if (confirmed(over_stripe && (within_window || mission.streak != 0U), TASK_STRIPE_TICKS)) {
            mission.on_stripe = true;
            mission.streak = 0U;
        }
    }

    if (mission.stripes == 2U ||
        (mission.stripes == 1U && !mission.on_stripe && mission.streak == 0U &&
         travelled(sample) >= TASK_CODE_WINDOW_CM)) {
        saved_task_code = mission.stripes;
        BT_TaskCode(mission.stripes);
        mark(sample);
        transition(AUTO1_TRACK_TO_G3);
        return track(true);
    }

    if (over_stripe || mission.on_stripe) {
        return straight_target(TASK_STRIPE_PPS);
    }
    return track(false);
}

static MissionOutput wait_until_still(const MissionSample *sample)
{
    uint32_t now = HAL_GetTick();
    if (sample->wheel_pulses || sample->periods != 1U) mission.quiet_ms = now;
    if (now - mission.stopped_ms >= AUTO1_SETTLE_TIMEOUT_MS) return fault();
    if (now - mission.quiet_ms >= AUTO1_SETTLE_MS) {
        switch (mission.state) {
        case AUTO1_SETTLE_RIGHT:
            LED_SetPattern(LED_TURN_RIGHT);
            transition(AUTO1_WAIT_RIGHT_LED);
            break;
        case AUTO1_SETTLE_BOX_A:
            if (saved_task_code != 1 && saved_task_code != 2) return fault();
            LED_SetPattern(saved_task_code == 1 ? LED_TASK_LEFT_FIRST : LED_TASK_RIGHT_FIRST);
            transition(AUTO1_CONFIRM_LED);
            break;
        case AUTO2_SETTLE_LEFT:
            LED_SetPattern(LED_TURN_LEFT);
            transition(AUTO2_WAIT_LEFT_LED);
            break;
        case AUTO2_SETTLE_BEFORE_SPIN:
            if (!MOTION_StartTurn(FINISH_SPIN_RIGHT, FINISH_SPIN_MAX_DEG, true, true,
                                  FINISH_SPIN_MIN_BLIND_DEG)) return fault();
            transition(AUTO2_SPIN_180);
            return step_motion(sample);
        case AUTO2_SETTLE_AFTER_SPIN:
            LED_SetPattern(LED_FINISH);
            transition(AUTO2_FINISH_LED);
            break;
        default:
            return fault();
        }
    }
    return (MissionOutput){.drive = MISSION_BRAKE};
}

static float prepare_sample(const MissionSample *sample)
{
    if (mission.needs_origin) {
        mark(sample);
        mission.needs_origin = false;
    }
    if (sample->periods != 1U) {
        mission.streak = 0U;
        mission.white_ticks = 0U;
    }
    const bool white = sample->mask == 0U;
    mission.white_ticks = white ? mission.white_ticks + 1U : 0U;
    return travelled(sample);
}

MissionOutput MISSION_UpdateAuto1(const MissionSample *sample)
{
    const float cm = prepare_sample(sample);
    const bool white = sample->mask == 0U;
    MissionOutput output = {.drive = MISSION_BRAKE};

    switch (mission.state) {
    case AUTO1_TRACK_TO_GAPS:
        if (confirmed(white && cm >= (mission.gap_count ? G2_REARM_CM : START_MIN_GAP_CM),
                      G12_WHITE_TICKS)) {
            return mission.gap_count ?
                start_straight(sample, AUTO1_CROSS_G2, G2_MAX_CM, G12_STRAIGHT_PPS, true) :
                start_straight(sample, AUTO1_CROSS_G1, G1_MAX_CM, G12_STRAIGHT_PPS, true);
        }
        break;
    case AUTO1_TASK_CODE:
        output = listen_for_task(sample);
        if (output.drive != MISSION_TRACK || output.reset_steering) return output;
        break;
    case AUTO1_TRACK_TO_G3:
        if (confirmed(white && cm >= TASK_TO_G3_CM, G3_WHITE_TICKS)) {
            if (!MOTION_StartArc(G3_TURN_RIGHT, G3_RADIUS_CM, G3_MAX_DEG, G3_OUTER_PPS,
                                 true, G3_MIN_BLIND_DEG)) return fault();
            transition(AUTO1_CROSS_G3);
            return step_motion(sample);
        }
        break;
    case AUTO1_FIND_RIGHT_90: {
        const bool corner = cm >= RIGHT_90_AFTER_G3_CM &&
            (sample->mask == RIGHT_90_MASK_WIDE || sample->mask == RIGHT_90_MASK_NARROW);
        if (confirmed(corner, RIGHT_90_TICKS)) {
            if (RIGHT_90_ADVANCE_CM <= 0.0f) return settle(AUTO1_SETTLE_RIGHT);
            return start_straight(sample, AUTO1_ADVANCE_RIGHT, RIGHT_90_ADVANCE_CM,
                                  RIGHT_90_ADVANCE_PPS, false);
        }
        if (corner) return straight_target(RIGHT_90_ADVANCE_PPS);
        break;
    }
    case AUTO1_FIND_BOX_A: {
        const bool marker = cm >= BOX_A_AFTER_TURN_CM && sample->mask == 15U;
        if (confirmed(marker, BOX_A_BLACK_TICKS)) {
            if (BOX_A_ENTER_CM <= 0.0f) return settle(AUTO1_SETTLE_BOX_A);
            return start_straight(sample, AUTO1_ENTER_BOX_A, BOX_A_ENTER_CM, BOX_A_ENTER_PPS, false);
        }
        if (marker) return straight_target(BOX_A_ENTER_PPS);
        break;
    }
    case AUTO1_CROSS_G1:
    case AUTO1_CROSS_G2:
    case AUTO1_CROSS_G3:
    case AUTO1_ADVANCE_RIGHT:
    case AUTO1_TURN_RIGHT_90:
    case AUTO1_ENTER_BOX_A:
        return step_motion(sample);
    case AUTO1_SETTLE_RIGHT:
    case AUTO1_SETTLE_BOX_A:
        return wait_until_still(sample);
    case AUTO1_WAIT_RIGHT_LED:
        if (LED_IsComplete()) {
            if (!MOTION_StartTurn(true, RIGHT_90_MAX_DEG, false, true, RIGHT_90_MIN_BLIND_DEG))
                return fault();
            transition(AUTO1_TURN_RIGHT_90);
            return step_motion(sample);
        }
        return output;
    case AUTO1_CONFIRM_LED:
        if (LED_IsComplete()) {
            LED_SetPattern(LED_OFF);
            transition(AUTO1_DONE);
            BT_Auto1Status("DONE");
        }
        return output;
    default:
        return output;
    }

    if (mission.white_ticks >= AUTO1_UNEXPECTED_WHITE_TICKS) return fault();
    return track(false);
}

MissionOutput MISSION_UpdateAuto2(const MissionSample *sample)
{
    const float cm = prepare_sample(sample);
    const bool white = sample->mask == 0U;
    const MissionOutput stopped = {.drive = MISSION_BRAKE};

    switch (mission.state) {
    case AUTO2_TRACK_TO_G4:
        if (confirmed(white && cm >= G4_MIN_START_CM, G4_WHITE_TICKS)) {
            if (!begin_straight(AUTO2_CROSS_G4, G4_MAX_CM, G4_STRAIGHT_PPS,
                                true, G4_MIN_BLIND_CM)) return fault();
            return step_motion(sample);
        }
        break;
    case AUTO2_FIND_LEFT_90: {
        const bool corner = cm >= LEFT_90_AFTER_G4_CM &&
            (sample->mask == LEFT_90_MASK_WIDE || sample->mask == LEFT_90_MASK_NARROW);
        if (confirmed(corner, LEFT_90_TICKS)) {
            if (LEFT_90_ADVANCE_CM <= 0.0f) return settle(AUTO2_SETTLE_LEFT);
            return start_straight(sample, AUTO2_ADVANCE_LEFT, LEFT_90_ADVANCE_CM,
                                  LEFT_90_ADVANCE_PPS, false);
        }
        if (corner) return straight_target(LEFT_90_ADVANCE_PPS);
        break;
    }
    case AUTO2_WAIT_LEFT_LED:
        if (!LED_IsComplete()) return stopped;
        if (!MOTION_StartTurn(false, LEFT_90_MAX_DEG, false, true, LEFT_90_MIN_BLIND_DEG))
            return fault();
        transition(AUTO2_TURN_LEFT_90);
        return step_motion(sample);
    case AUTO2_TRACK_TO_E:
        if (confirmed(white && cm >= ENTRY_E_AFTER_TURN_CM, ENTRY_E_WHITE_TICKS)) {
            if (ISLAND_ENTRY_CM > 0.0f) {
                return start_straight(sample, AUTO2_ISLAND_ENTER, ISLAND_ENTRY_CM,
                                      ISLAND_ENTRY_PPS, false);
            }
            if (!start_island(true)) return fault();
            return step_motion(sample);
        }
        break;
    case AUTO2_TRACK_TO_G5:
        if (confirmed(white && cm >= G5_AFTER_X_CM, G5_WHITE_TICKS)) {
            if (!begin_straight(AUTO2_CROSS_G5, G5_MAX_CM, G5_STRAIGHT_PPS,
                                true, G5_MIN_BLIND_CM)) return fault();
            return step_motion(sample);
        }
        break;
    case AUTO2_FIND_FINISH: {
        const bool marker = cm >= FINISH_AFTER_G5_CM && sample->mask == 15U;
        if (confirmed(marker, FINISH_BLACK_TICKS)) {
            if (FINISH_ENTER_CM <= 0.0f) return settle(AUTO2_SETTLE_BEFORE_SPIN);
            return start_straight(sample, AUTO2_ENTER_FINISH, FINISH_ENTER_CM,
                                  FINISH_ENTER_PPS, false);
        }
        if (marker) return straight_target(FINISH_ENTER_PPS);
        break;
    }
    case AUTO2_SETTLE_LEFT:
    case AUTO2_SETTLE_BEFORE_SPIN:
    case AUTO2_SETTLE_AFTER_SPIN:
        return wait_until_still(sample);
    case AUTO2_CROSS_G4:
    case AUTO2_ADVANCE_LEFT:
    case AUTO2_TURN_LEFT_90:
    case AUTO2_ISLAND_ENTER:
    case AUTO2_ISLAND_FIRST:
    case AUTO2_ISLAND_BRIDGE:
    case AUTO2_ISLAND_SECOND:
    case AUTO2_ISLAND_EXIT:
    case AUTO2_CROSS_G5:
    case AUTO2_ENTER_FINISH:
    case AUTO2_SPIN_180:
        return step_motion(sample);
    case AUTO2_FINISH_LED:
        if (LED_IsComplete()) {
            LED_SetPattern(LED_OFF);
            transition(AUTO2_DONE);
            BT_Auto2Status("DONE");
        }
        return stopped;
    default:
        return stopped;
    }

    if (mission.white_ticks >= AUTO1_UNEXPECTED_WHITE_TICKS) return fault();
    return track(false);
}
