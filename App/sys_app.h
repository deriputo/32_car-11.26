#ifndef SYS_APP_H
#define SYS_APP_H

typedef enum {
    SYS_MODE_IDLE,
    SYS_MODE_AUTO1,
    SYS_MODE_RC,
    SYS_MODE_AUTO2,
    SYS_MODE_ESTOP
} SysMode;

// 跨模式保留。后续阶段填入识别结果，本阶段不修改它。
extern volatile int saved_task_code;

void SYS_Init(void);
void SYS_Task(void);
float SYS_ForwardTarget(void);
SysMode SYS_GetMode(void);
void SYS_GetManualPwm(float *left, float *right);

#endif
