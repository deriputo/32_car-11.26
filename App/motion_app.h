#ifndef MOTION_APP_H
#define MOTION_APP_H
#include <stdbool.h>
#include <stdint.h>

/* ==================== 车辆物理标定参数（赛前务必实测修正） ==================== */
// 每厘米对应的单轮编码器脉冲数。初估约 20 槽 / 20 cm 轮周。
// 标定方法：发 TEST,STR,50，量实际距离 D(cm)，新值 = 旧值 * 50 / D。
#define WHEEL_PULSES_PER_CM 1.0f
// 左右轮有效轮距 W（单位 cm）。
// 标定方法：发 TEST,SPIN,180，量实际转角 A(度)，新值 = 旧值 * 180 / A。
#define WHEEL_TRACK_CM 13.5f

/* ==================== 盲跑运动原语控制参数 ==================== */
#define MOTION_SYNC_K       1.5f    // 左右轮位移同步纠偏增益（脉冲差 -> 目标速度修正）
#define MOTION_STRAIGHT_PPS 30.0f   // 空地测试直行默认目标轮速 (pps)
#define MOTION_OUTER_PPS    30.0f   // 空地测试画圆外轮默认目标轮速 (pps)
#define MOTION_PIVOT_PPS    28.0f   // 单轮定点转弯外轮目标轮速 (pps)
#define MOTION_MAX_PPS      100.0f  // 运动原语允许输出的最大目标轮速上限 (pps)
#define SPIN_PWM            55.0f   // 原地掉头的对称开环占空比 (%)，实车试跑初值
#define MOTION_TIMEOUT_MS   20000U  // 单个运动原语总超时保护 (20 秒)
#define MOTION_STALL_MS     2500U   // 有效进度停滞看门狗超时 (2.5 秒无进展即制动)

/* 运动原语执行结果状态 */
typedef enum {
    MOTION_READY,    // 空闲就绪
    MOTION_RUNNING,  // 正在执行中
    MOTION_DONE,     // 走完目标距离或转完目标角度正常结束
    MOTION_LINE,     // 过盲区后提前捕获黑线/定位线结束（不刹车，由上层同拍接回循迹）
    MOTION_TIMEOUT,  // 总超时或 2.5 秒有效进度停滞超时
    MOTION_ABORTED,  // 被急停或模式切换主动中止
    MOTION_FAULT     // 编码器单轮无脉冲或圆弧明显反向等路径故障
} MotionResult;

/* 每 20ms 输出给 pid_app.c 的驱动指令 */
typedef struct {
    float left;       // 左轮指令：direct_pwm=false 时为目标轮速(pps)，true 时为直接 PWM
    float right;      // 右轮指令：同上
    bool direct_pwm;  // true=跳过速度环直接输出 PWM（用于原地掉头反转）；false=送入速度内环
} MotionOutput;

/* 启动同步直行：沿起点脉冲差纠偏，支持走完定距或扫到任意黑线提前结束 */
bool MOTION_StartStraight(float speed_pps, uint32_t target_pulses, bool stop_on_line, uint32_t min_blind_pulses);
/* 启动定比圆弧：按车体中心半径 radius_cm 与圆心角 angle_deg 画圆（turn_right=true 向右转） */
bool MOTION_StartArc(bool turn_right, float radius_cm, float angle_deg, float outer_speed_pps,
                     bool stop_on_line, float min_blind_deg);
/* 启动定角转向：spin_in_place=false 单轮转弯(直角弯)，true 原地正反转(180°掉头) */
bool MOTION_StartTurn(bool turn_right, float angle_deg, bool spin_in_place,
                      bool capture_center_line, float min_blind_deg);
/* 启动单轮定点转弯，外轮使用调用方指定的目标轮速。 */
bool MOTION_StartPivot(bool turn_right, float angle_deg, float outer_speed_pps,
                       bool capture_center_line, float min_blind_deg);

/* 在 20ms PID 节拍中步进执行当前运动原语，返回左右轮驱动指令 */
MotionOutput MOTION_Update(uint32_t left, uint32_t right, uint8_t black_mask);
bool MOTION_IsActive(void);
MotionResult MOTION_GetResult(void);
void MOTION_Abort(void);
#endif
