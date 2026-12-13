#ifndef MISSION_INTERNAL_H
#define MISSION_INTERNAL_H

#include "mission_app.h"
#include "led_app.h"

// 仅供任务控制模块及主机测试使用。一个控制周期只由当前阶段接管驱动。
typedef struct {
    bool on_bar, held, off_center_exit;
    uint32_t col1_l, col1_r;
    uint32_t edge_ms, col1_end_ms, bar2_end_l, bar2_end_r, bar2_end_ms;
    uint8_t completed, streak;
    uint32_t ticks, edge_l, edge_r, edge_ticks;
    uint32_t bar_l, bar_r, bar_start_tick, width_pulses[2], width_ticks[2];
    uint32_t bar_ticks[2], full_ticks[2];
    uint8_t center_ticks;
    bool crossing_gap, anchored;
    float anchor_cm, positions[2], gap_start_cm, gap_cm;
    bool measuring_gap, edge_pending, edge_confirmed;
    uint8_t pending_mask;
    uint32_t pending_ms;
    float edge_cm, col1_search_cm;
} TaskReader;

typedef enum {
    TURN_FIND_SIGN, TURN_SETTLE, TURN_FLASH, TURN_FIND_CORNER, TURN_ADVANCE, TURN_PIVOT
} TurnPhase;

typedef struct { float brake, middle, final_pps, edge; } PivotSpeeds;

typedef struct {
    MissionState first, next;
    float sign_min_cm, pivot_pps;
    bool right;
    PivotSpeeds speeds;
} TurnPlan;

typedef enum { RING_STANDARD, RING_SLOW_EXIT } RingProfile;

typedef struct {
    MissionState find, next;
    float min_cm;
    bool reverse_order;
    RingProfile first, second;
} IslandPlan;

typedef enum { FIND_BARS, ENTER_ISLAND, FIRST_RING, ALIGN_RINGS, SECOND_RING } IslandPhase;

typedef enum { ALIGN_SHORT, ALIGN_TRACK, ALIGN_RECENTER, ALIGN_PROBE, ALIGN_RETURN } AlignPhase;

typedef enum { RING_RUNNING, RING_CANDIDATE, RING_SEARCH } RingPhase;
typedef struct {
    RingProfile profile;
    RingPhase phase;
    uint32_t since_ms;
    uint8_t edge_age, bar_guard, streak;
    bool right, previous_plain, late_probe;
} RingContext;

typedef enum { RIGHT_WAIT, RIGHT_RELOCK, RIGHT_READY } RightGate;
typedef struct {
    RightGate gate;
    uint8_t right_center, launch_outer, launch_prev;
    bool pivot_edge, sign_holding_straight, corner_seen_line;
} CornerContext;

typedef enum { CURVE_FOLLOW, CURVE_NORMAL, CURVE_TIGHT, CURVE_OPEN, CURVE_WIDE, CURVE_EXIT } CurvePhase;
typedef struct {
    CurvePhase phase;
    bool slow, solid_active, crossed_inside;
    float exit_goal_deg;
    uint32_t search_ms, search_l, search_r, bias_ms;
    uint32_t solid_l, solid_r;
    uint8_t exit_right_ticks;
} CurveContext;

typedef struct {
    uint8_t white_ticks, last_mask;
    float last_valid_error;
    uint32_t last_black_ms;
} LineHistory;

typedef struct {
    MissionState state;
    bool needs_origin;
    uint32_t mark_l, mark_r;
    float angle;
    uint8_t capture_kind, turn_streak;
    LineHistory line;
    TaskReader task;
    uint32_t finish_bridge_ms;
    bool finish_bridge;
    CurveContext curve;
    CornerContext corner;
    RingContext ring;

    // 普通循迹和丢线救援
    bool launch_seeking, gliding, recovering;
    uint32_t glide_l, glide_r, glide_start_ms;
    uint32_t recovery_l, recovery_r;
    uint8_t dash_center, entry_hits;
    uint32_t entry_l, entry_r;
    int8_t dash_side;

    // 出圆到首个右转之间交接的数据
    int8_t exit_bias;
    bool right_sign_armed;
    uint8_t sign_history;
    uint32_t settle_started_ms, quiet_since_ms;
    bool damping;
    uint32_t damp_start;
    uint8_t stable_ticks, link_ticks;

    // 双横线与两圈之间的对齐
    enum { SEEK_FIRST, LEAVE_FIRST, SEEK_SECOND, SKIP_STRIPE } bars;
    float first_bar_cm;
    uint32_t first_bar_ms, bar_sync_l, bar_sync_r;
    bool bar_syncing;
    AlignPhase align;
    bool align_probe_left, align_centered;
    uint32_t align_started_ms, align_ref_l, align_ref_r;
} MissionContext;

extern MissionContext mission;
extern const MissionOutput stopped;
extern const TurnPlan turn_plans[3];
extern const IslandPlan islands[2];

// mission_app.c
void transition(MissionState state);
MissionOutput stop_reason(unsigned reason);
MissionOutput fault(void);
float distance_from(const MissionSample *sample, uint32_t left, uint32_t right);
void mark(const MissionSample *sample);
float mission_cruise_pps(float cm);
bool turn_confirmed(bool matches, uint8_t ticks);
MissionOutput begin_settle(MissionState state);
MissionOutput settle_then_flash(const MissionSample *sample, LedPattern pattern, MissionState next);
MissionOutput straight_update(const MissionSample *sample);
MissionOutput start_distance(const MissionSample *sample, MissionState next, float cm, float pps);

// recovery_app.c
MissionOutput track(bool reset);
void observe_line(const MissionSample *sample);
MissionOutput reacquire(const MissionSample *sample);
bool side_pattern(uint8_t mask);
bool is_bar_mask(uint8_t mask);
bool is_plain_center(uint8_t mask);
bool was_centered(void);
bool center_white_ready(void);
MissionOutput wheel_targets(float left, float right);
MissionOutput equal_speed(float pps);
MissionOutput synced_straight(const MissionSample *sample, float base_pps,
                                     uint32_t ref_l, uint32_t ref_r);
void begin_glide(const MissionSample *sample);
MissionOutput white_straight(const MissionSample *sample, float pps);
MissionOutput probe_dir(float cm, bool left_first);
MissionOutput launch_white(const MissionSample *sample);
MissionOutput step_recovery(const MissionSample *sample);
MissionOutput track_or_recover(const MissionSample *sample);

// task_code_app.c
void confirm_task_edge(const MissionSample *sample, float cm);
MissionOutput read_task(const MissionSample *sample);

// curve_app.c
MissionOutput start_curve_gap(const MissionSample *sample, CurvePhase phase);
float curve_turned_deg(const MissionSample *sample);
MissionOutput follow_curve(const MissionSample *sample, float total_cm);

// corner_app.c
bool sign_confirmed(bool armed, uint8_t mask);
MissionOutput start_pivot(const TurnPlan *plan, const MissionSample *sample);
MissionOutput follow_turn(const MissionSample *sample, float cm);

// island_app.c
float exit_speed_scale(float deg);
MissionOutput follow_island(const IslandPlan *plan, const MissionSample *sample, float cm);

#endif
