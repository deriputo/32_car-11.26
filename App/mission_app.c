#include "mission_internal.h"
#include "main.h"
#include "bt_app.h"
#include "sys_app.h"
#include <math.h>

MissionContext mission;
const MissionOutput stopped = {.drive = MISSION_BRAKE};
static MissionState next_start = TRK_START_TO_DASH;
static MissionDiag last_fault;

void transition(MissionState state)
{
    const bool curve_swap =
        (state == TRK_CURVE_DASH && mission.state == TRK_CROSS_CURVE_GAP) ||
        (state == TRK_CROSS_CURVE_GAP && mission.state == TRK_CURVE_DASH);
    // 仅虚线圆的跟线和跨缺口共享圆弧进度。其他段落进入时从干净状态开始。
    if (!curve_swap) {
        mission.curve = (CurveContext){0};
        mission.sign_history = 0;
        mission.angle = 0;
    }
    mission.curve.phase = CURVE_FOLLOW;
    mission.curve.exit_right_ticks = 0;
    if (state < TRK_RIGHT_SETTLE || state > TRK_RIGHT_FIND_CORNER) mission.exit_bias = 0;
    mission.corner = (CornerContext){0};
    mission.ring = (RingContext){0};
    mission.line = (LineHistory){0};
    mission.task = (TaskReader){0};
    mission.damping = mission.gliding = false;
    mission.link_ticks = 0;
    mission.stable_ticks = mission.dash_center = mission.turn_streak = 0;
    mission.entry_hits = 0;
    mission.dash_side = 0;
    mission.bars = SEEK_FIRST;
    mission.bar_syncing = mission.align_probe_left = false;
    mission.finish_bridge = false;
    mission.state = state;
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

MissionDiag MISSION_Diagnostics(void)
{
    if (mission.state == TRK_FAULT) return last_fault;
    return (MissionDiag){mission.state, (uint32_t)(mission.angle + 0.5f),
                         mission.ring.streak, mission.state == TRK_DONE ? 6U : 0U,
                         mission.capture_kind, mission.recovering};
}

void MISSION_StartAuto1(void)
{
    const MissionState start = next_start;
    mission.capture_kind = 0;
    next_start = TRK_START_TO_DASH; // 跳段只影响下一次启动
    if (start <= TRK_TASK_CODE) saved_task_code = 0;
    mission.needs_origin = true;
    mission.recovering = false;
    mission.launch_seeking = true;
    mission.sign_history = 0U;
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

MissionOutput stop_reason(unsigned reason)
{
    last_fault = MISSION_Diagnostics();
    last_fault.stop_reason = reason;
    MOTION_Abort();
    BT_SetLedPattern(LED_OFF);
    transition(TRK_FAULT);
    BT_Auto1Status("FAULT");
    return stopped;
}

MissionOutput fault(void)
{
    return stop_reason(mission.gliding ? 1U : 5U);
}

float distance_from(const MissionSample *sample, uint32_t left, uint32_t right)
{
    // 先做无符号减法，再转浮点，允许累积脉冲回绕。
    return ((float)(sample->left - left) + (float)(sample->right - right)) /
           (2.0f * WHEEL_PULSES_PER_CM);
}

void mark(const MissionSample *sample)
{
    mission.mark_l = sample->left;
    mission.mark_r = sample->right;
}

float mission_cruise_pps(float cm)
{
    switch (mission.state) {
    case TRK_START_TO_DASH:
        return cm < START_DASH_PULL_MIN_CM ? START_DASH_CRUISE_PPS : 0.0f;
    case TRK_RIGHT_FIND_CORNER:
    case TRK_LEFT1_FIND_CORNER:
    case TRK_LEFT2_FIND_CORNER:
        return SIGN_CLEAR_PPS;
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

bool turn_confirmed(bool matches, uint8_t ticks)
{
    mission.turn_streak = matches ? mission.turn_streak + 1U : 0U;
    return mission.turn_streak >= ticks;
}

MissionOutput begin_settle(MissionState state)
{
    mission.settle_started_ms = mission.quiet_since_ms = HAL_GetTick();
    transition(state);
    return stopped;
}

MissionOutput settle_then_flash(const MissionSample *sample, LedPattern pattern, MissionState next)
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

MissionOutput straight_update(const MissionSample *sample)
{
    return (MissionOutput){.drive = MISSION_WHEELS,
        .wheels = MOTION_Update(sample->left, sample->right, sample->mask)};
}

MissionOutput start_distance(const MissionSample *sample, MissionState next, float cm, float pps)
{
    if (!(cm > 0.0f) ||
        !MOTION_StartStraight(pps, (uint32_t)ceilf(cm * WHEEL_PULSES_PER_CM), false, 0U))
        return fault();
    transition(next);
    return straight_update(sample);
}

static MissionOutput update_stage(const MissionSample *sample, float cm)
{
    if (mission.recovering) return step_recovery(sample);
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
        const bool stripe = cm >= FINISH_DETECT_CM && sample->mask == 0x0FU;
        if (turn_confirmed(stripe, ZEBRA_ENTRY_TICKS))
            return start_distance(sample, TRK_CROSS_FINISH, FINISH_CROSS_CM, FINISH_CROSS_PPS);
        if (cm >= FINISH_MIN_CM && (sample->mask & 9U) == 9U) {
            mission.finish_bridge = true;
            mission.finish_bridge_ms = HAL_GetTick();
            return equal_speed(SIGN_CRUISE_PPS);
        }
        if (mission.finish_bridge && !sample->mask && HAL_GetTick() - mission.finish_bridge_ms <= 60)
            return equal_speed(SIGN_CRUISE_PPS);
        mission.finish_bridge = false;
        return track_or_recover(sample);
    }
    case TRK_CROSS_FINISH: {
        const MissionOutput out = straight_update(sample);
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

// 只在任务码前、连接段和终点前的稳定区间增加共模速度，不改变转向差速。
static float link_boost(const MissionSample *sample, float cm)
{
    float end = 0.0f;
    float peak = LINK_BOOST_PPS;
    if (mission.state == TRK_TASK_CODE) {
        const TaskReader *t = &mission.task;
        cm -= t->anchor_cm;
        if (t->anchored && !t->edge_confirmed && t->gap_cm <= TASK_GAP_STRAIGHT_CM && !t->completed &&
            !t->on_bar && !t->streak && cm >= TASK_BOOST_BEGIN_CM && cm < TASK_BOOST_END_CM)
            end = TASK_BOOST_END_CM;
    } else if (mission.state == TRK_FIND_FINISH) {
        peak = FINISH_BOOST_PPS;
        if (cm >= 65 && cm < 85) end = 85;
    } else if (cm >= LINK_FIRST_BEGIN_CM && cm < LINK_FIRST_END_CM) end = LINK_FIRST_END_CM;
    else if (cm >= LINK_SECOND_BEGIN_CM && cm < LINK_SECOND_END_CM) end = LINK_SECOND_END_CM;
    if (!end || sample->periods != 1U || !is_plain_center(sample->mask)) {
        mission.link_ticks = 0;
        return 0.0f;
    }
    const unsigned full = LINK_STABLE_TICKS + (unsigned)peak - 1U;
    if (mission.link_ticks < full) ++mission.link_ticks;
    if (mission.link_ticks < LINK_STABLE_TICKS) return 0.0f;
    const float ramp = (float)(mission.link_ticks - LINK_STABLE_TICKS + 1U);
    return fminf(ramp, peak * (end - cm) / LINK_TAPER_CM);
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
        mission.line.white_ticks = 0U;
        // Restart debounce without losing the side needed for corner recovery.
        if (mission.state != TRK_RIGHT_FIND_CORNER && mission.state != TRK_LEFT1_FIND_CORNER &&
            mission.state != TRK_LEFT2_FIND_CORNER)
            mission.line.last_mask = 0U;
        mission.curve.solid_active = false;
        mission.turn_streak = 0U;
        mission.sign_history = 0U;
        mission.ring.streak = 0U;
        mission.task.center_ticks = 0U;
        mission.task.streak = 0U;
    }
    if (sample->mask != 0U) mission.line.white_ticks = 0U;
    else if (mission.line.white_ticks < UINT8_MAX) ++mission.line.white_ticks;
    if (mission.launch_seeking && sample->mask == 0U) return launch_white(sample);
    const bool was_pair = mission.line.last_mask == 6U;
    const bool regained = sample->mask != 0U && (mission.gliding || mission.launch_seeking);
    if (sample->mask != 0U) {
        if (regained) mission.entry_hits = 0;
        mission.launch_seeking = false;
        mission.gliding = false;
    }
    if (mission.state != TRK_FIND_FINISH || (sample->mask & 9U) != 9U ||
        distance_from(sample, mission.mark_l, mission.mark_r) < FINISH_MIN_CM)
        observe_line(sample);
    const float cm = distance_from(sample, mission.mark_l, mission.mark_r);

    MissionOutput out = update_stage(sample, cm);
    if (mission.damping) {
        if (sample->mask == 6 && sample->periods == 1) ++mission.stable_ticks;
        else mission.stable_ticks = 0;
        if (mission.stable_ticks >= PIVOT_SETTLE_TICKS || mission.recovering ||
            HAL_GetTick() - mission.damp_start >= PIVOT_SETTLE_MS)
            mission.damping = false;
    }
    if (out.drive == MISSION_TRACK) {
        out.reset_steering |= regained;
        const float travel = distance_from(sample, mission.mark_l, mission.mark_r);
        out.cruise_pps = mission_cruise_pps(travel);
        // Clip the steering spike at center crossings only. Leave edge recovery intact.
        if (mission.state == TRK_FIND_FINISH && travel < 16.0f &&
            (sample->mask == 6U || (was_pair && is_plain_center(sample->mask))))
            out.limit_turn = true;
        const bool boost_zone = mission.state == TRK_TASK_CODE ||
            ((mission.state == TRK_ISLAND2_FIND || mission.state == TRK_FIND_FINISH) && out.cruise_pps == 0.0f);
        if (boost_zone && !out.reset_steering && !mission.damping && !mission.recovering && !mission.gliding)
            out.boost_pps = link_boost(sample, travel);
        else mission.link_ticks = 0;
        if (mission.damping && is_plain_center(sample->mask)) {
            out.cruise_pps = PIVOT_SETTLE_PPS;
            out.limit_turn = true;
        }
    } else mission.link_ticks = 0;
    return out;
}
