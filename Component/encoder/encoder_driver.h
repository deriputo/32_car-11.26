#ifndef __ENCODER_DRIVER_H__
#define __ENCODER_DRIVER_H__

#include "mydefine.h"

extern uint8_t left_count;
extern uint8_t right_count;
extern uint8_t left_speed;
extern uint8_t right_speed;

extern uint8_t calculate_speed_with_filter(uint8_t wheel_id, uint8_t *count);

#endif


