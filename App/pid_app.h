#ifndef PID_APP_H
#define PID_APP_H

extern float target_left;
extern float target_right;

void PID_Init(void);
void PID_Task(void);

#endif
