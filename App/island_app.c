#include "mission_internal.h"
#include "main.h"
#include "sys_app.h"
#include <math.h>

const IslandPlan islands[] = {
    {TRK_ISLAND1_FIND, TRK_ISLAND2_FIND, ISLAND1_MIN_CM, false, RING_STANDARD, RING_STANDARD},
    {TRK_ISLAND2_FIND, TRK_FIND_FINISH, ISLAND2_MIN_CM, true, RING_SLOW_EXIT, RING_STANDARD},
};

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

float exit_speed_scale(float deg)
{
    if (deg <= RING_BRAKE_DEG) return 1;
    if (deg < ISLAND_RING_BLIND_DEG) {
        const float slope = (ISLAND_RING_OUTER_PPS - RING_EXIT_PPS) /
                            (ISLAND_RING_BLIND_DEG - RING_BRAKE_DEG);
        return (ISLAND_RING_OUTER_PPS - (deg - RING_BRAKE_DEG) * slope) / ISLAND_RING_OUTER_PPS;
    }
    return (deg < RING_FINAL_DEG ? RING_EXIT_PPS : RING_FINAL_PPS) / ISLAND_RING_OUTER_PPS;
}

static void filter_bar(RingContext *ring, const MissionSample *sample)
{
    if (is_bar_mask(sample->mask) || sample->periods != 1) {
        ring->bar_guard = RING_BAR_GUARD_TICKS;
        ring->edge_age = 0;
    } else if (ring->bar_guard) --ring->bar_guard;
}

// mark 始终保留首圈捕线时的计数。局部起点只供当前回正或搜线阶段使用。
static void align_phase(AlignPhase phase, const MissionSample *sample)
{
    mission.align_centered = phase == ALIGN_RECENTER && sample->periods == 1 && sample->mask == 6U;
    mission.align = phase;
    mission.align_ref_l = sample->left;
    mission.align_ref_r = sample->right;
}

static MissionOutput enter_alignment(const IslandPlan *plan, const MissionSample *sample)
{
    const bool first_right = mission.ring.right;
    mark(sample);
    transition((MissionState)(plan->find + ALIGN_RINGS));
    align_phase(is_plain_center(sample->mask) ? ALIGN_SHORT : ALIGN_TRACK, sample);
    mission.align_started_ms = HAL_GetTick();
    // 无侧向信息时先抵消上一圈的转向。后续外灯或单中灯可更新方向。
    mission.align_probe_left = sample->line_error == 0 ? first_right : sample->line_error < 0;
    return reacquire(sample);
}

static MissionOutput search_exit(const IslandPlan *plan, const MissionSample *sample)
{
    RingContext *ring = &mission.ring;
    if (HAL_GetTick() - ring->since_ms >= RING_SEARCH_MS ||
        distance_from(sample, mission.mark_l, mission.mark_r) >= RING_SEARCH_CM)
        return stop_reason(2U);
    filter_bar(ring, sample);
    if (ring->bar_guard || !is_plain_center(sample->mask)) ring->streak = 0;
    else if (++ring->streak >= 2) {
        mission.capture_kind = 3;
        if (mission.state == plan->find + SECOND_RING) {
            mark(sample);
            transition(plan->next);
            return reacquire(sample);
        }
        return enter_alignment(plan, sample);
    }
    if (ring->streak) return equal_speed(RING_SEARCH_CENTER_PPS);
    return ring->right ? wheel_targets(RING_SEARCH_INNER_PPS, RING_SEARCH_OUTER_PPS)
                       : wheel_targets(RING_SEARCH_OUTER_PPS, RING_SEARCH_INNER_PPS);
}

// 1~3 沿用蓝牙 capture_kind 的取值。PASSED_EXIT 仅用于内部回正。
typedef enum {
    NO_LINE = 0, CENTER_LINE = 1, FAST_CENTER = 2, EDGE_SWEEP = 3, PASSED_EXIT
} RingEvent;

// 方向只决定探头映射。两个配置共用横带过滤、边沿记录和连续捕线。
static RingEvent observe_ring(RingContext *ring, const MissionSample *sample, float deg)
{
    const uint8_t mask = sample->mask;
    const uint8_t edge = ring->right ? 8U : 1U;
    const uint8_t center = ring->right ? 4U : 2U;
    const bool slow = ring->profile == RING_SLOW_EXIT;
    filter_bar(ring, sample);
    if (sample->periods == 1 && !is_bar_mask(mask)) {
        if (mask == edge) ring->edge_age = RING_EDGE_TICKS;
        else if (mask == (ring->right ? 2U : 4U) || (mask & 9U)) ring->edge_age = 0;
        else if (ring->edge_age) --ring->edge_age;
    }
    const bool open = deg >= ISLAND_RING_BLIND_DEG && !ring->bar_guard;
    if (!(mask & 6U) || is_bar_mask(mask) || (slow && !open)) ring->streak = 0;
    else if (ring->streak < ISLAND_RING_CAPTURE_TICKS) ++ring->streak;
    const bool swept = deg >= RING_SWEEP_DEG && ring->edge_age && !ring->bar_guard;
    if (slow) {
        const uint32_t now = HAL_GetTick();
        const bool paired = open && is_plain_center(mask) && ring->previous_plain;
        ring->previous_plain = open && is_plain_center(mask);
        if (!open || now - ring->since_ms > RING_CANDIDATE_MS) ring->phase = RING_RUNNING;
        if (open && mask == center) {
            ring->phase = RING_CANDIDATE;
            ring->since_ms = now;
        } else if (mask) {
            if (ring->phase == RING_CANDIDATE && mask == (ring->right ? 1U : 8U)) return PASSED_EXIT;
            ring->phase = RING_RUNNING;
        }
        if (paired && !swept) return CENTER_LINE;
    } else if (mask == 6U && !ring->bar_guard && (deg >= RING_FAST_CENTER_DEG || swept)) {
        return FAST_CENTER;
    }
    if (swept && mask == center) return EDGE_SWEEP;
    return ring->streak >= ISLAND_RING_CAPTURE_TICKS ? CENTER_LINE : NO_LINE;
}

static MissionOutput ring_update(const IslandPlan *plan, const MissionSample *sample)
{
    RingContext *ring = &mission.ring;
    const uint32_t dl = sample->left - mission.mark_l, dr = sample->right - mission.mark_r;
    const float diff = ring->right ? (float)dl - dr : (float)dr - dl;
    mission.angle = fmaxf(0, diff) * 57.2957795f / (WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
    const unsigned prior_ticks = ring->streak;
    const bool recent_edge = ring->edge_age || ring->late_probe;
    const RingEvent event = observe_ring(ring, sample, mission.angle);
    const bool caught = event != NO_LINE && event != PASSED_EXIT;
    MotionOutput wheels = MOTION_Update(sample->left, sample->right, caught ? sample->mask & 6U : 0);
    if (MOTION_GetResult() == MOTION_LINE) mission.capture_kind = (uint8_t)event;
    if (event == PASSED_EXIT && MOTION_IsActive()) {
        MOTION_Abort();
        mark(sample);
        ring->phase = RING_SEARCH;
        ring->since_ms = HAL_GetTick();
        return search_exit(plan, sample);
    }
    // The left return on island 1 crosses the exit earlier than island 2.
    const bool left_return = mission.state == TRK_ISLAND1_SECOND && !ring->right;
    if ((left_return || mission.state == TRK_ISLAND2_SECOND) && MOTION_IsActive()) {
        const float exit_deg = left_return ? 335 : 345;
        const float brake_deg = left_return ? 310 : 315;
        if (ring->late_probe && mission.angle >= exit_deg && prior_ticks == 2 && !sample->mask && !ring->bar_guard) {
            MOTION_Abort();
            mark(sample);
            ring->phase = RING_SEARCH;
            ring->since_ms = HAL_GetTick();
            return search_exit(plan, sample);
        }
        ring->late_probe = mission.angle >= (left_return ? 325 : 338) && recent_edge && !ring->bar_guard &&
            ring->streak >= 1 && is_plain_center(sample->mask);
        if (mission.angle > brake_deg) {
            float scale = 1 - fminf(1, (mission.angle - brake_deg) / 25) * (8.0f / ISLAND_RING_OUTER_PPS);
            wheels.left *= scale;
            wheels.right *= scale;
        }
    }
    if (ring->profile == RING_SLOW_EXIT) {
        const float scale = exit_speed_scale(mission.angle);
        wheels.left *= scale;
        wheels.right *= scale;
    }
    return (MissionOutput){.drive = MISSION_WHEELS, .wheels = wheels};
}

static MissionOutput start_ring(const IslandPlan *plan, const MissionSample *sample, IslandPhase ring)
{
    bool right = saved_task_code == 2;
    if (plan->reverse_order) right = !right;
    if (ring == SECOND_RING) right = !right;
    const float radius = right ? ISLAND_RIGHT_RADIUS_CM : ISLAND_LEFT_RADIUS_CM;
    if (!MOTION_StartArc(right, radius, ISLAND_RING_MAX_DEG, ISLAND_RING_OUTER_PPS,
                         true, ISLAND_RING_BLIND_DEG)) return fault();
    mark(sample);
    transition((MissionState)(plan->find + ring));
    mission.ring.right = right;
    mission.ring.profile = ring == FIRST_RING ? plan->first : plan->second;
    return ring_update(plan, sample);
}

// 指向最后见线侧为正。单轮先做无符号减法处理计数回绕，轮差保留正负号。
static float align_diff_cm(const MissionSample *sample, uint32_t left, uint32_t right)
{
    const float dl = (float)(sample->left - left);
    const float dr = (float)(sample->right - right);
    return (mission.align_probe_left ? dr - dl : dl - dr) / WHEEL_PULSES_PER_CM;
}

static MissionOutput sweep_line(const MissionSample *sample)
{
    const float travel = distance_from(sample, mission.align_ref_l, mission.align_ref_r);
    const float local = align_diff_cm(sample, mission.align_ref_l, mission.align_ref_r);
    if (mission.align == ALIGN_PROBE) {
        const float net = align_diff_cm(sample, mission.mark_l, mission.mark_r);
        // 出环余转会令净轮差暂时为负。再次丢线时也不能用旧转角直接跳过首扫。
        if ((net >= ISLAND_ALIGN_SWEEP_DIFF_CM && local >= ISLAND_ALIGN_FRESH_DIFF_CM) ||
            travel >= ISLAND_ALIGN_SWEEP_MAX_CM) {
            align_phase(ALIGN_RETURN, sample);
        } else if (fabsf(mission.line.last_valid_error) >= 2.0f &&
                   net < ISLAND_ALIGN_PULL_DIFF_CM &&
                   HAL_GetTick() - mission.line.last_black_ms < ISLAND_ALIGN_PULL_MS) {
            return mission.align_probe_left ? wheel_targets(0, SIGN_CRUISE_PPS)
                                            : wheel_targets(SIGN_CRUISE_PPS, 0);
        }
    } else if (-local >= ISLAND_ALIGN_RETURN_DIFF_CM || travel >= ISLAND_ALIGN_RETURN_MAX_CM) {
        return fault();
    }
    const bool left = mission.align == ALIGN_PROBE ? mission.align_probe_left : !mission.align_probe_left;
    return left ? wheel_targets(ISLAND_ALIGN_INNER_PPS, ISLAND_ALIGN_OUTER_PPS)
                : wheel_targets(ISLAND_ALIGN_OUTER_PPS, ISLAND_ALIGN_INNER_PPS);
}

static MissionOutput align_rings(const IslandPlan *plan, const MissionSample *sample, float cm)
{
    if (cm > ISLAND_ALIGN_MAX_CM || HAL_GetTick() - mission.align_started_ms >= ISLAND_ALIGN_MAX_MS)
        return fault();

    const bool centered = sample->periods == 1 && sample->mask == 6U;
    const bool pair = centered && mission.align_centered;
    mission.align_centered = centered;
    const bool searching = mission.align == ALIGN_PROBE || mission.align == ALIGN_RETURN;
    if (sample->mask != 0U) {
        if (!is_bar_mask(sample->mask) && sample->line_error != 0)
            mission.align_probe_left = sample->line_error < 0;
        if (searching) {
            align_phase(ALIGN_RECENTER, sample);
            return reacquire(sample);
        }
        if (mission.align == ALIGN_SHORT) {
            if (sample->mask == 6U) return start_ring(plan, sample, SECOND_RING);
            if (cm >= ISLAND_ALIGN_SHORT_CM) align_phase(ALIGN_RECENTER, sample);
        } else {
            const bool aligned = mission.align == ALIGN_RECENTER
                ? distance_from(sample, mission.align_ref_l, mission.align_ref_r) >= (pair ? 1.0f : ISLAND_ALIGN_RECENTER_CM)
                : cm >= ISLAND_MID_ALIGN_CM;
            if (aligned && is_plain_center(sample->mask)) return start_ring(plan, sample, SECOND_RING);
        }
        return track(false);
    }

    if (searching) return sweep_line(sample);
    // 斜压线后若外灯消失，不能一直等到走满距离才限制单轮纠偏。
    const bool side = fabsf(mission.line.last_valid_error) >= 2.0f;
    const bool gap = mission.line.white_ticks >= LINE_LOST_TICKS;
    const bool passed_window = mission.align != ALIGN_RECENTER &&
        cm >= (mission.align == ALIGN_SHORT ? ISLAND_ALIGN_SHORT_CM : ISLAND_ALIGN_PROBE_CM);
    if (passed_window || (gap && (mission.align == ALIGN_RECENTER || side))) {
        mission.gliding = false;
        align_phase(ALIGN_PROBE, sample);
        return sweep_line(sample);
    }
    if (mission.line.last_mask == 6U || mission.gliding) return white_straight(sample, SIGN_CRUISE_PPS);
    return track(false);
}

MissionOutput follow_island(const IslandPlan *plan, const MissionSample *sample, float cm)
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
            (is_bar_mask(mission.line.last_mask) || mission.line.last_mask == 0x06U);
        const bool transient = sample->mask == 1 || sample->mask == 8 ||
            (!sample->mask && mission.line.white_ticks < LINE_LOST_TICKS && (mission.line.last_mask & 9));
        const bool bridge = transient && (mission.bars == LEAVE_FIRST || mission.bars == SEEK_SECOND) &&
            cm - mission.first_bar_cm <= DOUBLE_BAR_BRIDGE_CM &&
            HAL_GetTick() - mission.first_bar_ms <= DOUBLE_BAR_BRIDGE_MS;
        if (is_bar_mask(sample->mask) || centered_gap || bridge) {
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
    if (mission.ring.phase == RING_SEARCH) return search_exit(plan, sample);
    const MissionOutput out = phase == ENTER_ISLAND ? straight_update(sample) : ring_update(plan, sample);
    if (mission.ring.phase == RING_SEARCH || MOTION_IsActive()) return out;
    if (phase == ENTER_ISLAND)
        return MOTION_GetResult() == MOTION_DONE ? start_ring(plan, sample, FIRST_RING) : fault();
    // 两环均须实际捕回中央实线。仅编码器到角度上限时停车报错。
    if (MOTION_GetResult() != MOTION_LINE) {
        const MotionResult result = MOTION_GetResult();
        return stop_reason(result == MOTION_DONE ? 2U : result == MOTION_TIMEOUT ? 3U : 4U);
    }
    if (phase == FIRST_RING) {
        if (ISLAND_MID_ALIGN_CM <= 0.0f && sample->mask == 6U)
            return start_ring(plan, sample, SECOND_RING);
        return enter_alignment(plan, sample);
    }
    mark(sample);
    transition(plan->next);
    return reacquire(sample);
}
