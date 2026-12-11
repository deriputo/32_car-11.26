#ifndef MISSION_APP_H
#define MISSION_APP_H

#include "motion_app.h"

/* 新赛题考核项 1～10。距离为车体中心行程，以下均为上车标定初值。 */
#define CENTER_WHITE_MAX_CM        30.0f
#define CENTER_WHITE_MAX_MS        1500U
#define CENTER_WHITE_PPS           35.0f   // 与外环巡航目标一致
#define LAUNCH_WHITE_PPS           25.0f
#define LAUNCH_PROBE_OUTER_PPS     28.0f
#define LAUNCH_PROBE_INNER_PPS     16.0f
#define LAUNCH_STRAIGHT_CM          2.0f
#define LAUNCH_SWEEP_R_CM           3.0f
#define LAUNCH_SWEEP_L_CM           6.0f
#define LAUNCH_WHITE_MAX_CM        15.0f
#define LAUNCH_WHITE_MAX_MS        1500U
#define START_TO_S_CURVE_CM       115.0f   // 跨过底边虚线后，见黑切段
#define S_CURVE_MIN_CM            160.0f
#define TASK_CLEAR_WHITE_CM         4.5f   // 从次列下降沿首拍起算
#define TASK_CODE_WINDOW_CM        15.0f   // 两列确认上升沿之间的最大距离
#define TASK_SEARCH_MAX_CM        180.0f   // 首列搜索超距时按默认码进入大弯
#define TASK_FALLBACK_MIN_CM        20.0f
#define TASK_GAP_FALLBACK_CM         5.0f
#define TASK_FALLBACK_CODE           1U
#define TASK_CODE_MARGIN_CM        10.0f   // 窗口结束时仍压线，允许走出的额外距离
#define TASK_STRIPE_TICKS           2U     // 横带进入和离开均需连续确认
#define TASK_CRUISE_PPS            25.0f
#define TASK_STRIPE_PPS            25.0f

#define TASK_TO_CURVE_CM            5.0f   // 离开任务码后，到允许第一个圆弧缺口的距离
#define CURVE_DASH_TURN_RIGHT     false   // 附图从底边向东进入，逆时针左转
#define CURVE_DASH_RADIUS_CM       34.0f   // 车体中心的圆弧半径
#define CURVE_DASH_GAP_MAX_DEG     16.0f   // 标准半径圆弧的转角上限
#define CURVE_DASH_RECOVER_RADIUS_CM  20.0f   // 偏出圆外侧时的紧半径内切弧
#define CURVE_DASH_RECOVER_MAX_DEG    90.0f   // 紧半径内切弧的最大搜线转角
#define CURVE_DASH_BLIND_DEG        0.0f
#define CURVE_SPEED_SCALE           0.85f
#define CURVE_DASH_OUTER_PPS       (30.0f * CURVE_SPEED_SCALE)
#define CURVE_SIGN_ARM_DEG        140.0f
#define CURVE_ARC_STOP_DEG        205.0f
#define CURVE_DASH_MIN_TOTAL_CM   100.0f   // 计入跨弧形缺口的有效行程
#define CURVE_DASH_EXIT_SOLID_CM   18.0f   // 必须长于赛道上单段弧形虚线

#define LINE_LOST_TICKS             4U
#define CURVE_GAP_WHITE_TICKS       2U
#define SIGN_CLEAR_WHITE_TICKS      2U
#define CORNER_LOST_WHITE_TICKS     4U
#define SINGLE_CENTER_WHITE_TICKS  4U
#define CURVE_INSIDE_WHITE_TICKS   6U
#define CURVE_INSIDE_OUTER_WHITE_TICKS 6U
#define SINGLE_SOLID_RECOVER_TICKS 10U
#define UNEXPECTED_WHITE_TICKS      8U
#define CORNER_MAX_DEG            180.0f
#define CORNER_MIN_BLIND_DEG        0.0f

/* 三处转向标志与之后的实际直角。距离从本段捕线或灯灭起步处起算。 */
#define SETTLE_MS                   200U
#define SETTLE_TIMEOUT_MS          3000U
#define TURN_SIGN_TICKS               2U
#define SIGN_CLEAR_CM              12.0f
#define SIGN_CLEAR_MAX_CM          20.0f   // 超过此距离仍未见中心线，停车报故障
#define SIGN_CRUISE_PPS            25.0f
#define SIGN_CLEAR_PPS             38.0f
#define RIGHT_SIGN_AFTER_CURVE_CM   5.0f
#define LEFT1_SIGN_AFTER_TURN_CM    5.0f
#define LEFT2_SIGN_AFTER_TURN_CM    5.0f

#define RIGHT_90_MASK_WIDE          0x0EU
#define RIGHT_90_MASK_NARROW        0x0CU
#define LEFT_90_MASK_WIDE           0x07U
#define LEFT_90_MASK_NARROW         0x03U
#define CORNER_90_TICKS               2U
#define CORNER_90_ADVANCE_CM        2.0f
#define CORNER_90_ADVANCE_PPS      28.0f
#define CORNER_90_PIVOT_PPS        38.0f
#define LEFT2_CORNER_PIVOT_PPS     28.0f
#define CORNER_90_MAX_DEG         145.0f
#define CORNER_90_MIN_BLIND_DEG    65.0f

/* 双横线、无迹环岛和斑马线。距离均从本路段入口起算。 */
#define ISLAND1_MIN_CM             0.0f
#define ISLAND2_MIN_CM           120.0f
#define DOUBLE_LINE_TICKS            2U
#define DOUBLE_LINE_MIN_GAP_CM     4.0f
#define DOUBLE_LINE_MAX_GAP_CM    15.0f
#define DOUBLE_LINE_PPS           36.0f
#define ISLAND_ENTRY_CM            2.0f
#define ISLAND_LEFT_RADIUS_CM     13.0f
#define ISLAND_RIGHT_RADIUS_CM    13.0f
#define ISLAND_RING_BLIND_DEG    318.0f
#define ISLAND_RING_CAPTURE_TICKS   3U
#define ISLAND_RING_MAX_DEG      375.0f
#define ISLAND_RING_OUTER_PPS     50.0f
#define ISLAND_MID_ALIGN_CM        3.0f
#define ISLAND_EXIT_CALM_CM       10.0f
#define ISLAND_ALIGN_PROBE_CM      6.0f
#define ISLAND_ALIGN_RECENTER_CM   2.0f
#define ISLAND_ALIGN_MAX_CM       28.0f
#define ISLAND_ALIGN_MAX_MS       2500U
#define FINISH_MIN_CM             42.0f
#define ZEBRA_ENTRY_TICKS            2U
#define FINISH_CROSS_CM           18.0f
#define FINISH_CROSS_PPS          36.0f

/* 数值直接用于 STG1。每处转向的六个连续编号按相同的动作顺序排列。 */
typedef enum {
    TRK_INACTIVE = 0,
    TRK_START_TO_DASH = 1,
    TRK_CROSS_DASH = 2,
    TRK_S_CURVE = 3,
    TRK_TASK_CODE = 4,
    TRK_CURVE_DASH = 5,
    TRK_CROSS_CURVE_GAP = 6,
    TRK_DONE = 7,
    TRK_FAULT = 8,
    TRK_RIGHT_FIND_SIGN = 9,
    TRK_RIGHT_SETTLE,
    TRK_RIGHT_FLASH,
    TRK_RIGHT_FIND_CORNER,
    TRK_RIGHT_ADVANCE,
    TRK_RIGHT_TURN,
    TRK_LEFT1_FIND_SIGN,
    TRK_LEFT1_SETTLE,
    TRK_LEFT1_FLASH,
    TRK_LEFT1_FIND_CORNER,
    TRK_LEFT1_ADVANCE,
    TRK_LEFT1_TURN,
    TRK_LEFT2_FIND_SIGN,
    TRK_LEFT2_SETTLE,
    TRK_LEFT2_FLASH,
    TRK_LEFT2_FIND_CORNER,
    TRK_LEFT2_ADVANCE,
    TRK_LEFT2_TURN,
    TRK_ISLAND1_FIND, TRK_ISLAND1_ENTER, TRK_ISLAND1_FIRST, TRK_ISLAND1_ALIGN, TRK_ISLAND1_SECOND,
    TRK_ISLAND2_FIND, TRK_ISLAND2_ENTER, TRK_ISLAND2_FIRST, TRK_ISLAND2_ALIGN, TRK_ISLAND2_SECOND,
    TRK_FIND_FINISH, TRK_CROSS_FINISH, TRK_FINISH_SETTLE, TRK_FINISH_FLASH
} MissionState;

typedef struct {
    uint32_t left, right; // 累计轮脉冲
    uint32_t periods;     // 本拍覆盖的 20 ms 周期数
    bool wheel_pulses;   // 本次采样左右轮有任意一个脉冲
    float line_error;    // 左负右正，已校正探头顺序
    uint8_t mask;        // bit 0 为最左探头，bit 3 为最右
} MissionSample;

typedef enum { MISSION_BRAKE, MISSION_TRACK, MISSION_WHEELS } MissionDrive;

typedef struct {
    MissionDrive drive;
    MotionOutput wheels;
    bool reset_steering;
    float cruise_pps;    // 循迹基础速度，0.0f 使用默认巡航
} MissionOutput;

bool MISSION_SelectStartStage(uint16_t stage);
void MISSION_StartAuto1(void);
void MISSION_CancelAuto1(void);
MissionOutput MISSION_UpdateAuto1(const MissionSample *sample);

#endif
