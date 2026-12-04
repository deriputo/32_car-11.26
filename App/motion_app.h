#ifndef MOTION_APP_H
#define MOTION_APP_H
#include <stdbool.h>
#include <stdint.h>

// 初估约 20 槽 / 20 cm 轮周。实测后用旧值乘以指令距离/实际距离。
#define WHEEL_PULSES_PER_CM 1.0f
#define WHEEL_TRACK_CM 13.5f
#define MOTION_SYNC_K 1.5f
#define MOTION_STRAIGHT_PPS 30.0f
#define MOTION_OUTER_PPS 30.0f
#define MOTION_PIVOT_PPS 20.0f
#define MOTION_MAX_PPS 100.0f
#define SPIN_PWM 30.0f
#define MOTION_TIMEOUT_MS 20000U
#define MOTION_STALL_MS 2500U

typedef enum { MOTION_READY, MOTION_RUNNING, MOTION_DONE, MOTION_LINE,
               MOTION_TIMEOUT, MOTION_ABORTED, MOTION_FAULT } MotionResult;
typedef struct { float left, right; bool direct_pwm; } MotionOutput;
bool MOTION_StartStraight(float speed_pps, uint32_t target_pulses, bool stop_on_line, uint32_t min_blind_pulses);
bool MOTION_StartArc(bool turn_right, float radius_cm, float angle_deg, float outer_speed_pps,
                     bool stop_on_line, float min_blind_deg);
bool MOTION_StartTurn(bool turn_right, float angle_deg, bool spin_in_place,
                      bool capture_center_line, float min_blind_deg);
MotionOutput MOTION_Update(uint32_t left, uint32_t right, uint8_t black_mask);
bool MOTION_IsActive(void);
MotionResult MOTION_GetResult(void);
void MOTION_Abort(void);
#endif
