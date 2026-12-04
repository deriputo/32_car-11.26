#ifndef __PID_APP_H__
#define __PID_APP_H__

#include "mydefine.h"

extern float target_left;
extern float target_right;

typedef struct
{
    float kp;          
    float ki;          
    float kd;          
    float out_min;     
    float out_max;    
} PidParams_t;

void PID_Init(void);
void PID_Task(float left_speed, float right_speed);

#endif
