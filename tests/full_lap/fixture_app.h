#include <stdint.h>
#define __MOTOR_APP_H_
#define __TRACK_APP_H_
void motor_break(void);
void motor_set_l(float speed);
void motor_set_r(float speed);
void light_read(void);
extern uint8_t light[4];
