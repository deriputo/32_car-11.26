#ifndef MISSION_APP_H
#define MISSION_APP_H

#include "motion_app.h"

/* ============================================================================
 * 第一段自主循迹（AUTO1）场地参数（以下为试跑初值，赛前按正式公布尺寸调整）
 * 路线：起点 S -> S 弯 -> G1 -> G2 -> 地面任务码 -> G3(左弧) -> 右直角 -> A 框
 * ============================================================================ */
#define CORNER_MAX_DEG           120.0f  // 普通弯丢线搜寻的最大转角
#define CORNER_MIN_BLIND_DEG      20.0f  // 转过此角度才允许中间探头捕线
#define START_MIN_GAP_CM          60.0f  // 起步过完 S 弯后才允许监听 G1 断口的最小距离 (cm)
#define G12_WHITE_TICKS            2U    // 全白连续确认拍数（2 拍 = 40ms），防地面反光误判
#define G1_MAX_CM                 20.0f  // G1 短断口允许盲走的最大上限距离 (cm)
#define G2_MAX_CM                 45.0f  // G2 长断口允许盲走的最大上限距离 (cm)
#define G12_BLIND_MIN_CM           1.0f  // 跨断口起步最小盲区距离，防止刚开始就误捕旧线边沿
#define G12_STRAIGHT_PPS          30.0f  // 跨 G1/G2 同步直行目标速度 (pps)
#define G2_REARM_CM                5.0f  // 过完 G1 后至少再走多少 cm 才开始监听 G2
#define TASK_AFTER_G2_CM           2.0f  // 过完 G2 后至少走多少 cm 才开始监听任务码横条

/* 地面任务码（1 条或 2 条横向细条）参数 */
#define TASK_STRIPE_TICKS          2U    // 进入/离开横条的连续确认拍数
#define TASK_STRIPE_PPS           35.0f  // 压在横条上时临时直行的目标速度（防止横条干扰转向）
#define TASK_CODE_WINDOW_CM       14.0f  // 第 1 条横条后沿起，监听第 2 条横条的最大距离窗口 (cm)
#define TASK_TO_G3_CM              5.0f  // 锁定任务码后，至少再走多少 cm 才开始监听 G3 弯道断口

/* G3 弯道断口参数（附图为逆时针左转大圆弧） */
#define G3_WHITE_TICKS             2U    // G3 全白确认拍数
#define G3_RADIUS_CM              30.0f  // G3 所在弯道车体中心圆弧半径 (cm)
#define G3_MAX_DEG                95.0f  // G3 弯道盲跑最大允许转角上限 (度)
#define G3_MIN_BLIND_DEG           5.0f  // G3 起步捕线最小盲区角 (度)
#define G3_OUTER_PPS              30.0f  // G3 弯道盲跑外轮目标速度 (pps)
#define G3_TURN_RIGHT             false  // false=左转圆弧，true=右转圆弧（场地镜像时可翻转）

/* 第一段右直角弯（先停稳 -> 右灯闪 2 次 -> 单轮右转 90° -> 灭灯） */
// 掩码约定：bit 0 最左，bit 3 最右。0x0E=0111(右三路黑)，0x0C=0011(右两路黑)
#define RIGHT_90_MASK_WIDE         0x0EU
#define RIGHT_90_MASK_NARROW       0x0CU
#define RIGHT_90_TICKS             2U    // 右直角特征连续确认拍数
#define RIGHT_90_AFTER_G3_CM       5.0f  // 过完 G3 后至少走多少 cm 才监听右直角
#define RIGHT_90_ADVANCE_CM        2.0f  // 扫到直角线后再前进对准车轮转轴的距离 (cm)，设 0 跳过
#define RIGHT_90_ADVANCE_PPS      20.0f  // 对轴微移速度 (pps)
#define RIGHT_90_MAX_DEG         110.0f  // 右转 90° 允许的最大转角上限 (度)
#define RIGHT_90_MIN_BLIND_DEG    65.0f  // 右转至少转过多少度后才允许中间探头捕新线（防假退出）

/* A 框停靠与任务码灯光确认参数 */
#define BOX_A_BLACK_TICKS          2U    // A 框停靠全黑横条确认拍数
#define BOX_A_AFTER_TURN_CM        2.0f  // 右转完成后至少走多少 cm 才监听 A 框横条
#define BOX_A_ENTER_CM            12.0f  // 压到停靠线后再向前驶入使整车入框的距离 (cm)
#define BOX_A_ENTER_PPS           20.0f  // 驶入 A 框速度 (pps)
#define AUTO1_SETTLE_MS          200U    // “真停稳”判据：连续无编码器脉冲时长 (ms)
#define AUTO1_SETTLE_TIMEOUT_MS 3000U    // 等待停稳的最长超时保护 (ms)
#define AUTO1_UNEXPECTED_WHITE_TICKS 8U  // 普通循迹阶段意外持续全白多少拍(160ms)直接判故障

/* ============================================================================
 * 第二段自主运行（AUTO2）场地参数（赛前按实测复核）
 * 路线：B 框 -> G4 -> 左直角 -> 入口 E -> 无迹双岛 8 字 -> 出口 X -> G5 -> 终点 T 掉头
 * ============================================================================ */
#define G4_MIN_START_CM             8.0f // B 框起步后至少走多少 cm 才监听 G4 断口
#define G4_WHITE_TICKS              2U
#define G4_MAX_CM                  30.0f // G4 直线断口最大盲走距离 (cm)
#define G4_STRAIGHT_PPS            30.0f
#define G4_MIN_BLIND_CM             1.0f

/* 第二段左直角弯（0x07=1110 左三路黑，0x03=1100 左两路黑） */
#define LEFT_90_MASK_WIDE           0x07U
#define LEFT_90_MASK_NARROW         0x03U
#define LEFT_90_TICKS               2U
#define LEFT_90_AFTER_G4_CM         5.0f
#define LEFT_90_ADVANCE_CM          2.0f // 左直角对轴距离 (cm)
#define LEFT_90_ADVANCE_PPS        20.0f
#define LEFT_90_MAX_DEG           110.0f
#define LEFT_90_MIN_BLIND_DEG      65.0f

/* 入口 E 与无迹双岛 8 字绕行参数（左岛顺时针=右转圆，右岛逆时针=左转圆） */
#define ENTRY_E_AFTER_TURN_CM       5.0f // 左直角完成后至少走多少 cm 才监听入口 E 离开黑线
#define ENTRY_E_WHITE_TICKS         2U
#define ISLAND_ENTRY_CM            12.0f // 离开 E 线后直行进入两岛中心切点的距离 (cm)，0 则跳过
#define ISLAND_ENTRY_PPS           25.0f
#define ISLAND_LEFT_RADIUS_CM      30.0f // 左岛绕行半径 (cm)，可独立微调补偿地面打滑
#define ISLAND_LEFT_DEG           360.0f // 左岛绕行目标圈角 (度)
#define ISLAND_RIGHT_RADIUS_CM     30.0f // 右岛绕行半径 (cm)
#define ISLAND_RIGHT_DEG          360.0f // 右岛绕行目标圈角 (度)
#define ISLAND_OUTER_PPS           30.0f // 绕岛外轮目标速度 (pps)
#define ISLAND_BRIDGE_CM            0.0f // 两岛衔接处的过渡直行距离 (cm)，默认 0 紧贴衔接
#define ISLAND_EXIT_MAX_CM         35.0f // 绕完第二岛后直行搜寻出口 X 线的最大距离 (cm)
#define ISLAND_EXIT_BLIND_CM        4.0f // 出口直行捕线最小盲区距离 (cm)
#define ISLAND_EXIT_PPS            25.0f

/* G5 直线断口参数 */
#define G5_AFTER_X_CM               5.0f // 捕获出口 X 后至少走多少 cm 才监听 G5
#define G5_WHITE_TICKS              2U
#define G5_MAX_CM                  30.0f
#define G5_STRAIGHT_PPS            30.0f
#define G5_MIN_BLIND_CM             1.0f

/* 终点到位标记 T 与框内 180° 原地掉头参数 */
#define FINISH_AFTER_G5_CM          5.0f  // 过完 G5 后至少走多少 cm 才监听终点 T 全黑横条
#define FINISH_BLACK_TICKS          2U
#define FINISH_ENTER_CM            12.0f  // 压到 T 线后继续直行让整车居中的入框距离 (cm)
#define FINISH_ENTER_PPS           20.0f
#define FINISH_SPIN_RIGHT          true   // 掉头旋转方向：true=向右原地掉头，false=向左
#define FINISH_SPIN_MAX_DEG       205.0f  // 原地掉头编码器最大转角上限 (度)
#define FINISH_SPIN_MIN_BLIND_DEG 145.0f  // 至少转过多少度后才允许中间探头咬住纵向定位线刹停

/* 状态机枚举：两段各自从 0 开始上报（STG1 / STG2），AUTO2 内部加 32 偏移区分 */
typedef enum {
    AUTO1_INACTIVE = 0,          // STG1,0  : 第一段未运行
    AUTO1_TRACK_TO_GAPS = 1,     // STG1,1  : 循迹过 S 弯并寻找 G1/G2 直线断口
    AUTO1_CROSS_G1 = 2,          // STG1,2  : 同步直行跨越 G1 短断口
    AUTO1_CROSS_G2 = 3,          // STG1,3  : 同步直行跨越 G2 长断口
    AUTO1_TASK_CODE = 4,         // STG1,4  : 读取 1 或 2 条任务码横条并写入 saved_task_code
    AUTO1_TRACK_TO_G3 = 5,       // STG1,5  : 循迹沿左转圆弧接近 G3 弯道断口
    AUTO1_CROSS_G3 = 6,          // STG1,6  : 定比圆弧跨越 G3 弯道断口
    AUTO1_FIND_RIGHT_90 = 7,     // STG1,7  : 循迹寻找右直角特征
    AUTO1_ADVANCE_RIGHT = 8,     // STG1,8  : 右直角短距前进对准转轴
    AUTO1_SETTLE_RIGHT = 9,      // STG1,9  : 刹车等待 200ms 无脉冲真停稳
    AUTO1_WAIT_RIGHT_LED = 10,   // STG1,10 : 等待右转向灯闪两次(共 2s)结束
    AUTO1_TURN_RIGHT_90 = 11,    // STG1,11 : 单轮右转 90° 并捕线
    AUTO1_FIND_BOX_A = 12,       // STG1,12 : 循迹寻找 A 框全黑停靠线
    AUTO1_ENTER_BOX_A = 13,      // STG1,13 : 同步直行整车驶入 A 框
    AUTO1_SETTLE_BOX_A = 14,     // STG1,14 : 刹车等待 200ms 无脉冲真停稳
    AUTO1_CONFIRM_LED = 15,      // STG1,15 : 按任务码闪烁左右灯确认结果
    AUTO1_DONE = 16,             // STG1,16 : 第一段完成，保持停车等待切遥控
    AUTO1_FAULT = 17,            // STG1,17 : 第一段异常停车

    AUTO2_INACTIVE = 32,         // STG2,0  : 第二段未运行
    AUTO2_TRACK_TO_G4,           // STG2,1  : B 框起步循迹寻找 G4 断口
    AUTO2_CROSS_G4,              // STG2,2  : 同步直行跨越 G4
    AUTO2_FIND_LEFT_90,          // STG2,3  : 循迹寻找左直角特征
    AUTO2_ADVANCE_LEFT,          // STG2,4  : 左直角短距前进对准转轴
    AUTO2_SETTLE_LEFT,           // STG2,5  : 刹车等待 200ms 无脉冲停稳
    AUTO2_WAIT_LEFT_LED,         // STG2,6  : 等待左转向灯闪两次结束
    AUTO2_TURN_LEFT_90,          // STG2,7  : 单轮左转 90° 并捕线
    AUTO2_TRACK_TO_E,            // STG2,8  : 循迹至入口 E 并检测离开黑线
    AUTO2_ISLAND_ENTER,          // STG2,9  : 离开 E 线直行进入双岛切点
    AUTO2_ISLAND_FIRST,          // STG2,10 : 绕行第一岛 (360° 定比圆弧)
    AUTO2_ISLAND_BRIDGE,         // STG2,11 : 两岛衔接过渡直行（0cm 时跳过）
    AUTO2_ISLAND_SECOND,         // STG2,12 : 绕行第二岛 (360° 反向定比圆弧)
    AUTO2_ISLAND_EXIT,           // STG2,13 : 同步直行向下捕获出口 X 循迹线
    AUTO2_TRACK_TO_G5,           // STG2,14 : 捕获 X 后循迹寻找 G5 断口
    AUTO2_CROSS_G5,              // STG2,15 : 同步直行跨越 G5
    AUTO2_FIND_FINISH,           // STG2,16 : 循迹寻找终点到位标记 T(全黑)
    AUTO2_ENTER_FINISH,          // STG2,17 : 同步直行整车进入终点框中心
    AUTO2_SETTLE_BEFORE_SPIN,    // STG2,18 : 掉头前等待 200ms 无脉冲停稳
    AUTO2_SPIN_180,              // STG2,19 : 原地 180° 掉头并捕获纵向定位线
    AUTO2_SETTLE_AFTER_SPIN,     // STG2,20 : 掉头后等待 200ms 无脉冲停稳
    AUTO2_FINISH_LED,            // STG2,21 : 双灯同步闪两次(0.5s 亮/灭)
    AUTO2_DONE,                  // STG2,22 : 比赛完成，锁死停车
    AUTO2_FAULT                  // STG2,23 : 第二段异常停车
} MissionState;

/* 每 20ms 由 pid_app.c 喂给任务状态机的感知快照 */
typedef struct {
    uint32_t left, right;  // 当前左右轮累计编码器脉冲
    uint32_t periods;      // 距离上一拍经过的 20ms 周期数（正常为 1）
    bool wheel_pulses;     // 本拍左右轮是否有任意脉冲（用于判定“真停稳”）
    float line_error;      // PID 已校正方向：左负右正
    uint8_t mask, detected;// 已按物理左->右校正的 4 路压黑位掩码、压黑总路数
} MissionSample;

/* 任务状态机输出给 pid_app.c 的执行方式 */
typedef enum {
    MISSION_BRAKE,   // 停车制动并清空控制器
    MISSION_TRACK,   // 交给外环 PD 循迹 + 内环速度闭环
    MISSION_WHEELS   // 直接按 wheels(目标轮速或开环 PWM) 驱动左右轮
} MissionDrive;

typedef struct {
    MissionDrive drive;
    MotionOutput wheels;
    bool reset_steering;   // true=刚捕线切回循迹，重置外环 PID 并用当拍误差对齐微分初值
} MissionOutput;

void MISSION_StartAuto1(void);
void MISSION_CancelAuto1(void);
MissionOutput MISSION_UpdateAuto1(const MissionSample *sample);
void MISSION_StartAuto2(void);
void MISSION_CancelAuto2(void);
MissionOutput MISSION_UpdateAuto2(const MissionSample *sample);

#endif
