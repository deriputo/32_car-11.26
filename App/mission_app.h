#ifndef MISSION_APP_H
#define MISSION_APP_H

#include "motion_app.h"

// 以下为试跑起点。赛道尺寸以现场公布数据和实测为准。
#define START_MIN_GAP_CM          60.0f
#define G12_WHITE_TICKS            2U
#define G1_MAX_CM                 20.0f
#define G2_MAX_CM                 45.0f
#define G12_BLIND_MIN_CM           1.0f
#define G12_STRAIGHT_PPS          30.0f
#define G2_REARM_CM                5.0f
#define TASK_AFTER_G2_CM           2.0f

#define TASK_STRIPE_TICKS          2U
#define TASK_STRIPE_PPS           35.0f
#define TASK_CODE_WINDOW_CM       14.0f
#define TASK_TO_G3_CM              5.0f

#define G3_WHITE_TICKS             2U
#define G3_RADIUS_CM              30.0f
#define G3_MAX_DEG                95.0f
#define G3_MIN_BLIND_DEG           5.0f
#define G3_OUTER_PPS              30.0f
#define G3_TURN_RIGHT             false

// bit 0 最左，bit 3 最右。以下对应按物理顺序显示的 0111、0011。
#define RIGHT_90_MASK_WIDE         0x0EU
#define RIGHT_90_MASK_NARROW       0x0CU
#define RIGHT_90_TICKS             2U
#define RIGHT_90_AFTER_G3_CM       5.0f
#define RIGHT_90_ADVANCE_CM        2.0f
#define RIGHT_90_ADVANCE_PPS      20.0f
#define RIGHT_90_MAX_DEG         110.0f
#define RIGHT_90_MIN_BLIND_DEG    65.0f

#define BOX_A_BLACK_TICKS          2U
#define BOX_A_AFTER_TURN_CM        2.0f
#define BOX_A_ENTER_CM            12.0f
#define BOX_A_ENTER_PPS           20.0f
#define AUTO1_SETTLE_MS          200U
#define AUTO1_SETTLE_TIMEOUT_MS 3000U
#define AUTO1_UNEXPECTED_WHITE_TICKS 8U

// 第二段试跑初值，距离和角度需按实测复核。
#define G4_MIN_START_CM             8.0f
#define G4_WHITE_TICKS              2U
#define G4_MAX_CM                  30.0f
#define G4_STRAIGHT_PPS            30.0f
#define G4_MIN_BLIND_CM             1.0f

// bit 0 最左。按物理顺序显示为 1110、1100。
#define LEFT_90_MASK_WIDE           0x07U
#define LEFT_90_MASK_NARROW         0x03U
#define LEFT_90_TICKS               2U
#define LEFT_90_AFTER_G4_CM         5.0f
#define LEFT_90_ADVANCE_CM          2.0f
#define LEFT_90_ADVANCE_PPS        20.0f
#define LEFT_90_MAX_DEG           110.0f
#define LEFT_90_MIN_BLIND_DEG      65.0f

#define ENTRY_E_AFTER_TURN_CM       5.0f
#define ENTRY_E_WHITE_TICKS         2U
#define ISLAND_ENTRY_CM            12.0f
#define ISLAND_ENTRY_PPS           25.0f
#define ISLAND_LEFT_RADIUS_CM      30.0f
#define ISLAND_LEFT_DEG           360.0f
#define ISLAND_RIGHT_RADIUS_CM     30.0f
#define ISLAND_RIGHT_DEG          360.0f
#define ISLAND_OUTER_PPS           30.0f
#define ISLAND_BRIDGE_CM            0.0f
#define ISLAND_EXIT_MAX_CM         35.0f
#define ISLAND_EXIT_BLIND_CM        4.0f
#define ISLAND_EXIT_PPS            25.0f

#define G5_AFTER_X_CM               5.0f
#define G5_WHITE_TICKS              2U
#define G5_MAX_CM                  30.0f
#define G5_STRAIGHT_PPS            30.0f
#define G5_MIN_BLIND_CM             1.0f

#define FINISH_AFTER_G5_CM          5.0f
#define FINISH_BLACK_TICKS          2U
#define FINISH_ENTER_CM            12.0f
#define FINISH_ENTER_PPS           20.0f
#define FINISH_SPIN_RIGHT          true
#define FINISH_SPIN_MAX_DEG       205.0f
#define FINISH_SPIN_MIN_BLIND_DEG 145.0f

// 两段各自从状态 0 开始上报，AUTO2 的内部枚举加偏移避开 AUTO1。
typedef enum {
    AUTO1_INACTIVE = 0,
    AUTO1_TRACK_TO_GAPS = 1,
    AUTO1_CROSS_G1 = 2,
    AUTO1_CROSS_G2 = 3,
    AUTO1_TASK_CODE = 4,
    AUTO1_TRACK_TO_G3 = 5,
    AUTO1_CROSS_G3 = 6,
    AUTO1_FIND_RIGHT_90 = 7,
    AUTO1_ADVANCE_RIGHT = 8,
    AUTO1_SETTLE_RIGHT = 9,
    AUTO1_WAIT_RIGHT_LED = 10,
    AUTO1_TURN_RIGHT_90 = 11,
    AUTO1_FIND_BOX_A = 12,
    AUTO1_ENTER_BOX_A = 13,
    AUTO1_SETTLE_BOX_A = 14,
    AUTO1_CONFIRM_LED = 15,
    AUTO1_DONE = 16,
    AUTO1_FAULT = 17,

    AUTO2_INACTIVE = 32,
    AUTO2_TRACK_TO_G4,
    AUTO2_CROSS_G4,
    AUTO2_FIND_LEFT_90,
    AUTO2_ADVANCE_LEFT,
    AUTO2_SETTLE_LEFT,
    AUTO2_WAIT_LEFT_LED,
    AUTO2_TURN_LEFT_90,
    AUTO2_TRACK_TO_E,
    AUTO2_ISLAND_ENTER,
    AUTO2_ISLAND_FIRST,
    AUTO2_ISLAND_BRIDGE,
    AUTO2_ISLAND_SECOND,
    AUTO2_ISLAND_EXIT,
    AUTO2_TRACK_TO_G5,
    AUTO2_CROSS_G5,
    AUTO2_FIND_FINISH,
    AUTO2_ENTER_FINISH,
    AUTO2_SETTLE_BEFORE_SPIN,
    AUTO2_SPIN_180,
    AUTO2_SETTLE_AFTER_SPIN,
    AUTO2_FINISH_LED,
    AUTO2_DONE,
    AUTO2_FAULT
} MissionState;

typedef struct {
    uint32_t left, right;
    uint32_t periods;
    bool wheel_pulses;
    uint8_t mask, detected;
} MissionSample;

typedef enum { MISSION_BRAKE, MISSION_TRACK, MISSION_WHEELS } MissionDrive;
typedef struct {
    MissionDrive drive;
    MotionOutput wheels;
    bool reset_steering;
} MissionOutput;

void MISSION_StartAuto1(void);
void MISSION_CancelAuto1(void);
MissionOutput MISSION_UpdateAuto1(const MissionSample *sample);
void MISSION_StartAuto2(void);
void MISSION_CancelAuto2(void);
MissionOutput MISSION_UpdateAuto2(const MissionSample *sample);

#endif
