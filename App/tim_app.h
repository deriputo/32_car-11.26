#ifndef TIM_APP_H
#define TIM_APP_H

#include <stdbool.h>
#include <stdint.h>

#define SPEED_SAMPLE_PERIOD_MS 20U

typedef struct {
    uint32_t sequence;
    uint32_t left_count;
    uint32_t right_count;
} SpeedSample;

void timer_init(void);
bool timer_take_speed_sample(SpeedSample *sample);

#endif
