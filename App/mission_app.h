#ifndef MISSION_APP_H
#define MISSION_APP_H

#include "motion_app.h"

#include "car_config.h"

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
    bool reset_steering, limit_turn;
    float boost_pps;     // 仅当拍有效，不能随全白防抖沿用
    float cruise_pps;    // 循迹基础速度，0.0f 使用默认巡航
} MissionOutput;

bool MISSION_SelectStartStage(uint16_t stage);
typedef struct { uint32_t stage, angle_deg, capture_ticks, stop_reason, capture_kind, recovering; } MissionDiag;
MissionDiag MISSION_Diagnostics(void);
void MISSION_StartAuto1(void);
void MISSION_CancelAuto1(void);
MissionOutput MISSION_UpdateAuto1(const MissionSample *sample);

#endif
