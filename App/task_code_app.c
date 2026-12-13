#include "mission_internal.h"
#include "main.h"
#include "bt_app.h"
#include "sys_app.h"

static void report_task_code(uint8_t code, char source)
{
    TaskReader *t = &mission.task;
    // A late reacquisition shortens both distances. Limit correction to the
    // observed sweep and keep the middle row outside the position gates.
    // On an oblique return the outer sensor can arrive late. Reference the
    // start of the white gap using the measured 17 cm nominal span.
    const float extra = t->edge_confirmed ? t->gap_cm - TASK_NOMINAL_GAP_CM :
        t->gap_cm <= 20 ? 0 : t->gap_cm >= 27 ? 7 : t->gap_cm - 20;
    const float a = t->positions[0] ? t->positions[0] + extra : 0;
    const float b = t->positions[1] ? t->positions[1] + extra : 0;
    const bool front = a >= 35 && a <= 43;
    const bool rear = (a >= TASK_REAR_MIN_CM && a <= 52) || (b >= TASK_REAR_MIN_CM && b <= 52);
    if (front && rear) {
        source = 'C';
        code = TASK_FALLBACK_CODE;
    } else if (front || rear) {
        source = t->edge_confirmed ? 'E' : 'P';
        code = front ? 2 : 1;
    }
    if (source == 'D' && a > 43 && a < TASK_REAR_MIN_CM) source = 'M';
    if (source == 'D' && !t->anchored) source = 'L';
    saved_task_code = code;
    BT_TaskCode(code, source, (unsigned)(t->positions[0] * 10),
                (unsigned)(t->positions[1] * 10), (unsigned)(t->gap_cm * 10));
}

static MissionOutput task_fallback(const MissionSample *sample, bool cross_gap)
{
    report_task_code(TASK_FALLBACK_CODE, 'D');
    mark(sample);
    if (cross_gap) return start_curve_gap(sample, CURVE_NORMAL);
    transition(TRK_CURVE_DASH);
    return reacquire(sample);
}

static MissionOutput cross_task_gap(const MissionSample *sample)
{
    begin_glide(sample);
    const float cm = distance_from(sample, mission.glide_l, mission.glide_r);
    if (cm >= TASK_GAP_MAX_CM || HAL_GetTick() - mission.glide_start_ms >= TASK_GAP_MAX_MS)
        return fault();
    if (cm < TASK_GAP_STRAIGHT_CM)
        return synced_straight(sample, TASK_GAP_FAST_PPS, mission.glide_l, mission.glide_r);
    const float sweep = cm - TASK_GAP_STRAIGHT_CM;
    if (sweep < TASK_GAP_LEFT_CM)
        return wheel_targets(LAUNCH_PROBE_INNER_PPS, LAUNCH_PROBE_OUTER_PPS);
    if (sweep < TASK_GAP_LEFT_CM + TASK_GAP_RIGHT_CM)
        return wheel_targets(LAUNCH_PROBE_OUTER_PPS, LAUNCH_PROBE_INNER_PPS);
    return equal_speed(TASK_CRUISE_PPS);
}

void confirm_task_edge(const MissionSample *sample, float cm)
{
    TaskReader *t = &mission.task;
    if (!t->edge_pending) return;
    if (sample->periods != 1 || cm - t->anchor_cm > TASK_EDGE_CONFIRM_CM ||
        HAL_GetTick() - t->pending_ms > TASK_EDGE_CONFIRM_MS ||
        (sample->mask && sample->mask != t->pending_mask && !is_plain_center(sample->mask))) {
        t->edge_pending = false;
    } else if (is_plain_center(sample->mask)) {
        t->edge_pending = false;
        t->anchored = t->edge_confirmed = true;
    }
}

MissionOutput read_task(const MissionSample *sample)
{
    TaskReader *task = &mission.task;
    const bool center = (sample->mask & 0x06U) != 0U;
    const uint8_t mask = sample->mask;
    const bool on_bar = is_bar_mask(mask);
    const float search_cm = distance_from(sample, mission.mark_l, mission.mark_r);
    // Measure uninterrupted white independently of the speed/probe strategy.
    if (sample->periods != 1U) task->measuring_gap = false;
    confirm_task_edge(sample, search_cm);
    if (!mask && !task->edge_pending && !task->completed && !task->on_bar && !task->anchored) {
        if (!task->measuring_gap && search_cm < TASK_GAP_FALLBACK_MIN_CM && was_centered()) {
            task->measuring_gap = true;
            task->gap_start_cm = search_cm;
        }
    } else if (task->measuring_gap) {
        const float gap = search_cm - task->gap_start_cm;
        task->measuring_gap = false;
        const bool edge = mask == 1U || mask == 8U;
        if ((is_plain_center(mask) || edge) && gap >= 12 && gap <= 28) {
            task->anchored = !edge;
            task->edge_pending = edge;
            task->pending_mask = mask;
            task->pending_ms = HAL_GetTick();
            task->anchor_cm = search_cm;
            task->gap_cm = gap;
        }
    }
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
                const float pos = (col ? task->col1_search_cm : 0) + task->edge_cm - task->anchor_cm;
                if (task->anchored && pos > 0 && pos < 99) task->positions[col] = pos;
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
        (is_bar_mask(mission.line.last_mask) || mission.line.last_mask == 0x06U);
    // Apply the search gate only on entry; a crossing can extend past 100 cm.
    if (searching && !task->anchored && mask == 0U && !mission.gliding && search_cm < TASK_GAP_FALLBACK_MIN_CM &&
        task->center_ticks >= TASK_GAP_CENTER_TICKS)
        task->crossing_gap = true;
    if (searching && mask == 0x06U) {
        if (task->center_ticks < TASK_GAP_CENTER_TICKS) ++task->center_ticks;
    } else {
        task->center_ticks = 0U;
    }
    if (task->crossing_gap && searching && mask == 0U) return cross_task_gap(sample);
    task->crossing_gap = false;
    if (searching && mask == 0U && mission.gliding && search_cm >= TASK_GAP_FALLBACK_MIN_CM &&
        distance_from(sample, mission.glide_l, mission.glide_r) >= TASK_GAP_FALLBACK_CM)
        return task_fallback(sample, true);
    // A single inner sensor before the long gap can leave a large turn in
    // the PID white hold. Synchronize immediately at the slower approach speed.
    const bool approach = search_cm >= TASK_APPROACH_MIN_CM && search_cm <= TASK_APPROACH_MAX_CM &&
                          !task->anchored && was_centered();
    if (searching && mask == 0U && search_cm < TASK_GAP_FALLBACK_MIN_CM &&
        (approach || center_white_ready())) {
        begin_glide(sample);
        const float glide_cm = distance_from(sample, mission.glide_l, mission.glide_r);
        if (glide_cm < TASK_WHITE_PROBE_CM) return white_straight(sample, TASK_CRUISE_PPS);
        if (glide_cm >= CENTER_WHITE_MAX_CM ||
            HAL_GetTick() - mission.glide_start_ms >= CENTER_WHITE_MAX_MS) return fault();
        return probe_dir(glide_cm - TASK_WHITE_PROBE_CM, true);
    }
    if (between_bars) return white_straight(sample, TASK_STRIPE_PPS);
    if (!tracking && !clean_white && mission.line.white_ticks >= UNEXPECTED_WHITE_TICKS) return fault();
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
        report_task_code(first_is_middle ? 1U : 2U, 'S');
        if (clean_white) {
            mission.mark_l = task->bar2_end_l;
            mission.mark_r = task->bar2_end_r;
        } else {
            mark(sample);
        }
        const uint8_t trailing_white_ticks = mission.line.white_ticks;
        transition(TRK_CURVE_DASH);
        if (clean_white) {
            mission.line.white_ticks = trailing_white_ticks;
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
