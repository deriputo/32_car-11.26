#ifndef __PID_APP_H__
#define __PID_APP_H__

#include "mydefine.h"

extern PID_T pid_angle;       
extern uint8_t target_left;
extern uint8_t target_right;

typedef struct
{
    float kp;          
    float ki;          
    float kd;          
    float out_min;     
    float out_max;    
} PidParams_t;

void PID_Init(void);
void PID_Task(void);

#endif
