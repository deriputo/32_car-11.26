#ifndef PID_APP_H
#define PID_APP_H

// 左右轮目标速度，单位为脉冲/秒，由循迹外环更新。
extern float target_left;
extern float target_right;

// 启动采样定时器前初始化，在主循环中调用 PID_Task 消费定时样本。
void PID_Init(void);
void PID_Task(void);
void PID_ResetControllers(void);

#endif
