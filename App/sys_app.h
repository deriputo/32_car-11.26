#ifndef SYS_APP_H
#define SYS_APP_H

/* 整车顶层运行模式 */
typedef enum {
    SYS_MODE_IDLE,   // 上电默认待命：停车灭灯，允许执行空地标定 TEST,* 和 LED,TEST,*
    SYS_MODE_AUTO1,  // 新赛题单圈自主入口（当前实现考核项 1～4）
    SYS_MODE_RC,     // 蓝牙遥控绕障（双灯常亮，带 400ms 断连看门狗和三档调速）
    SYS_MODE_AUTO2,  // 兼容 MODE,AUTO2 的停车预留模式
    SYS_MODE_ESTOP   // 全局急停锁定态：刹车灭灯，须明确收到新 MODE 指令才能退出
} SysMode;

// 任务码：1=遮挡，2=未遮挡，0=未知。两处环岛分别采用相反顺序。
// 新一轮从起点、S 弯或任务码启动时清零，续考大弯时可保留已有结果。
extern volatile int saved_task_code;

void SYS_Init(void);
void SYS_Task(void);
float SYS_ForwardTarget(void);
SysMode SYS_GetMode(void);
void SYS_GetManualPwm(float *left, float *right);

#endif
