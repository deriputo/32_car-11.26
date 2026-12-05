#ifndef SYS_APP_H
#define SYS_APP_H

/* 整车顶层运行模式 */
typedef enum {
    SYS_MODE_IDLE,   // 上电默认待命：停车灭灯，允许执行空地标定 TEST,* 和 LED,TEST,*
    SYS_MODE_AUTO1,  // 第一段自主循迹（S 弯 -> G1/G2 -> 任务码 -> G3 -> 右直角 -> A 框）
    SYS_MODE_RC,     // 蓝牙遥控绕障（双灯常亮，带 400ms 断连看门狗和三档调速）
    SYS_MODE_AUTO2,  // 第二段自主运行（G4 -> 左直角 -> 无迹双岛 -> G5 -> 终点 180° 掉头）
    SYS_MODE_ESTOP   // 全局急停锁定态：刹车灭灯，须明确收到新 MODE 指令才能退出
} SysMode;

// 第一段识别到的地面任务码（1=先左岛后右岛，2=先右岛后左岛，0=未识别）。
// 切换遥控或急停时均保留，仅重新进入 AUTO1 时清零，或在 IDLE 下由 TEST,TASK 预设。
extern volatile int saved_task_code;

void SYS_Init(void);
void SYS_Task(void);
float SYS_ForwardTarget(void);
SysMode SYS_GetMode(void);
void SYS_GetManualPwm(float *left, float *right);

#endif
