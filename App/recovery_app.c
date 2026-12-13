#include "mission_internal.h"
#include "main.h"
#include <math.h>

MissionOutput track(bool reset)
{
    return (MissionOutput){.drive = MISSION_TRACK, .reset_steering = reset};
}

void observe_line(const MissionSample *sample)
{
    if (sample->mask == 0U) return;
    mission.line.last_mask = sample->mask;
    mission.line.last_black_ms = HAL_GetTick();
    mission.line.last_valid_error = sample->line_error;
}

MissionOutput reacquire(const MissionSample *sample)
{
    observe_line(sample);
    return track(true);
}

bool side_pattern(uint8_t mask)
{
    return mask == 0x03U || mask == 0x07U || mask == 0x0CU || mask == 0x0EU;
}

bool is_bar_mask(uint8_t mask)
{
    return (mask & ((mask >> 2) | (mask >> 3))) != 0U;
}

bool is_plain_center(uint8_t mask)
{
    return mask == 2U || mask == 4U || mask == 6U;
}

bool was_centered(void)
{
    return is_plain_center(mission.line.last_mask);
}

static bool is_dashed_stage(void)
{
    return mission.state == TRK_START_TO_DASH || mission.state == TRK_CURVE_DASH;
}

bool center_white_ready(void)
{
    const bool seeking_first = mission.state == TRK_TASK_CODE &&
                               mission.task.completed == 0U && !mission.task.on_bar;
    return mission.gliding || mission.line.last_mask == 0x06U ||
           ((is_dashed_stage() || seeking_first) && was_centered() && mission.line.white_ticks >= SINGLE_CENTER_WHITE_TICKS);
}

MissionOutput wheel_targets(float left, float right)
{
    return (MissionOutput){.drive = MISSION_WHEELS, .wheels = {.left = left, .right = right}};
}

MissionOutput equal_speed(float pps)
{
    return wheel_targets(pps, pps);
}

MissionOutput synced_straight(const MissionSample *sample, float base_pps,
                                     uint32_t ref_l, uint32_t ref_r)
{
    const float dl = (float)(sample->left - ref_l);
    const float dr = (float)(sample->right - ref_r);
    const float correction = MOTION_SYNC_K * (dl - dr);
    return wheel_targets(fminf(MOTION_MAX_PPS, fmaxf(0.0f, base_pps - correction)),
                         fminf(MOTION_MAX_PPS, fmaxf(0.0f, base_pps + correction)));
}

void begin_glide(const MissionSample *sample)
{
    if (mission.gliding) return;
    mission.gliding = true;
    mission.glide_l = sample->left;
    mission.glide_r = sample->right;
    mission.glide_start_ms = HAL_GetTick();
}

MissionOutput white_straight(const MissionSample *sample, float pps)
{
    begin_glide(sample);
    if (distance_from(sample, mission.glide_l, mission.glide_r) >= CENTER_WHITE_MAX_CM ||
        HAL_GetTick() - mission.glide_start_ms >= CENTER_WHITE_MAX_MS) return fault();
    return synced_straight(sample, pps, mission.glide_l, mission.glide_r);
}

MissionOutput probe_dir(float cm, bool left_first)
{
    if (cm >= LAUNCH_SWEEP_R_CM + LAUNCH_SWEEP_L_CM)
        return wheel_targets(LAUNCH_WHITE_PPS, LAUNCH_WHITE_PPS);
    const bool sweep_left = cm < LAUNCH_SWEEP_R_CM ? left_first : !left_first;
    return sweep_left ? wheel_targets(LAUNCH_PROBE_INNER_PPS, LAUNCH_PROBE_OUTER_PPS)
                      : wheel_targets(LAUNCH_PROBE_OUTER_PPS, LAUNCH_PROBE_INNER_PPS);
}

MissionOutput launch_white(const MissionSample *sample)
{
    begin_glide(sample);
    const float cm = distance_from(sample, mission.glide_l, mission.glide_r);
    const float end = mission.state == TRK_START_TO_DASH ? START_WHITE_MAX_CM : LAUNCH_WHITE_MAX_CM;
    if (cm >= end || HAL_GetTick() - mission.glide_start_ms >= LAUNCH_WHITE_MAX_MS)
        return fault();
    if (cm < LAUNCH_STRAIGHT_CM)
        return synced_straight(sample, LAUNCH_WHITE_PPS, mission.glide_l, mission.glide_r);
    return probe_dir(cm - LAUNCH_STRAIGHT_CM, false);
}

MissionOutput step_recovery(const MissionSample *sample)
{
    const MotionOutput wheels = MOTION_Update(sample->left, sample->right, sample->mask);
    if (MOTION_IsActive()) return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
    if (MOTION_GetResult() != MOTION_LINE) return fault();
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
    if (mission.state == TRK_RIGHT_FIND_CORNER) {
        mission.corner.gate = RIGHT_RELOCK;
        mission.corner.right_center = 0;
    }
    if (mission.state == TRK_TASK_CODE)
        confirm_task_edge(sample, distance_from(sample, mission.mark_l, mission.mark_r));
    mission.task.measuring_gap = false;
    mission.recovering = false;
    mission.line.white_ticks = 0U;
    return reacquire(sample);
}

MissionOutput track_or_recover(const MissionSample *sample)
{
    if (mission.state == TRK_START_TO_DASH) {
        if (sample->periods != 1 || (sample->mask && sample->mask != 1)) mission.entry_hits = 0;
        if (sample->mask == 1 && sample->periods == 1) {
            if (!mission.entry_hits) {
                mission.entry_l = sample->left;
                mission.entry_r = sample->right;
            }
            if (mission.entry_hits < 2) ++mission.entry_hits;
        }
        if (sample->mask != 6 || sample->periods != 1) mission.dash_center = 0;
        else if (mission.dash_center < DASH_CENTER_CLEAR_TICKS &&
                 ++mission.dash_center == DASH_CENTER_CLEAR_TICKS) mission.dash_side = 0;
    }
    if (mission.state == TRK_START_TO_DASH && sample->mask && sample->line_error != 0)
        mission.dash_side = sample->line_error < 0 ? -1 : 1;
    const bool has_side = mission.line.last_mask != 0U && mission.line.last_mask != 15U &&
        (side_pattern(mission.line.last_mask) || fabsf(mission.line.last_valid_error) >= 2.0f);
    if (sample->mask == 0U) {
        const float cm = distance_from(sample, mission.mark_l, mission.mark_r);
        if (mission.state == TRK_START_TO_DASH && cm >= START_DASH_PULL_MIN_CM &&
            mission.gliding) {
            const float sweep = distance_from(sample, mission.glide_l, mission.glide_r) - DASH_PROBE_CM;
            if (sweep >= 0) {
                if (sweep + DASH_PROBE_CM >= CENTER_WHITE_MAX_CM ||
                    HAL_GetTick() - mission.glide_start_ms >= CENTER_WHITE_MAX_MS) return fault();
                if (sweep >= 3 * DASH_SWEEP_CM) return wheel_targets(START_DASH_CRUISE_PPS, START_DASH_CRUISE_PPS);
                // No fresh side evidence: coast briefly, then use a gentler first sweep.
                if (!mission.dash_side && sweep < DASH_COAST_CM)
                    return synced_straight(sample, DASH_COAST_PPS, mission.glide_l, mission.glide_r);
                if (!mission.dash_side && sweep < DASH_SWEEP_CM)
                    return wheel_targets(DASH_GENTLE_INNER_PPS, DASH_GENTLE_OUTER_PPS);
                const bool left = (mission.dash_side <= 0) == (sweep < DASH_SWEEP_CM);
                return left ? wheel_targets(LAUNCH_PROBE_INNER_PPS, LAUNCH_PROBE_OUTER_PPS)
                            : wheel_targets(LAUNCH_PROBE_OUTER_PPS, LAUNCH_PROBE_INNER_PPS);
            }
        }
        if (mission.state == TRK_START_TO_DASH && has_side && cm >= START_DASH_PULL_MIN_CM) {
            begin_glide(sample);
            if (distance_from(sample, mission.glide_l, mission.glide_r) >= CENTER_WHITE_MAX_CM ||
                HAL_GetTick() - mission.glide_start_ms >= CENTER_WHITE_MAX_MS) return fault();
            // Count rotation already supplied by the initial outer-sensor correction.
            if (mission.entry_hits == 2 && cm < START_ENTRY_END_CM &&
                HAL_GetTick() - mission.glide_start_ms < START_ENTRY_PULL_MS) {
                const float diff = (float)(sample->right - mission.entry_r) -
                                   (float)(sample->left - mission.entry_l);
                if (diff < START_ENTRY_DIFF_CM * WHEEL_PULSES_PER_CM)
                    return wheel_targets(19, START_DASH_PULL_OUTER_PPS);
                mission.entry_hits = 0;
            }
            return mission.line.last_valid_error < 0.0f
                ? wheel_targets(START_DASH_PULL_INNER_PPS, START_DASH_PULL_OUTER_PPS)
                : wheel_targets(START_DASH_PULL_OUTER_PPS, START_DASH_PULL_INNER_PPS);
        }
        if (center_white_ready()) {
            const float cruise = mission_cruise_pps(cm);
            return white_straight(sample, cruise > 0.0f ? cruise : CENTER_WHITE_PPS);
        }
    }
    const bool solid_single_center = !is_dashed_stage() &&
        (mission.line.last_mask == 0x02U || mission.line.last_mask == 0x04U);
    const unsigned recover_ticks = solid_single_center ? SINGLE_SOLID_RECOVER_TICKS : LINE_LOST_TICKS;
    if (mission.line.white_ticks == recover_ticks && (has_side || solid_single_center)) {
        if (!MOTION_StartTurn(mission.line.last_valid_error > 0.0f, CORNER_MAX_DEG,
                              false, true, CORNER_MIN_BLIND_DEG)) return fault();
        mission.recovery_l = sample->left;
        mission.recovery_r = sample->right;
        mission.recovering = true;
        return step_recovery(sample);
    }
    if (!solid_single_center && mission.line.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
    return track(false);
}
