#include "cascade_app.h"
#include "encoder_driver.h"
#include "pid_app.h"
#include "tim_app.h"
#include "track_app.h"

#define SPEED_WINDOW_SIZE 5U
#define CRUISE_SPEED_PPS 50.0f
#define MAX_TARGET_SPEED_PPS 100.0f
#define STEERING_KP 12.0f
#define STEERING_KI 0.0f
#define STEERING_KD 0.0f
#define LINE_ACTIVE_LEVEL 0U
#define LINE_SENSOR_ORDER_REVERSED 0U

typedef struct {
    uint32_t periods;
    uint32_t left_pulses;
    uint32_t right_pulses;
} SpeedWindowEntry;

static SpeedSample previous_sample;
static SpeedWindowEntry speed_window[SPEED_WINDOW_SIZE];
static uint8_t window_index;
static PID_T steering_pid;

static bool read_line_error(float *error)
{
    static const int8_t weights[4] = {-3, -1, 1, 3};
    int16_t sum = 0;
    uint8_t detected = 0;

    light_read();
    for (uint8_t i = 0; i < 4; ++i) {
        if (light[i] == LINE_ACTIVE_LEVEL) {
            sum += weights[i];
            ++detected;
        }
    }

    // Neither a blank track nor a fully covered array gives a steering direction.
    if (detected == 0U || detected == 4U) {
        return false;
    }

    *error = (float)sum / detected;
    if (LINE_SENSOR_ORDER_REVERSED) {
        *error = -*error;
    }
    return true;
}

void Cascade_Init(void)
{
    const float steering_limit =
        fminf(CRUISE_SPEED_PPS, MAX_TARGET_SPEED_PPS - CRUISE_SPEED_PPS);

    Encoder_ReadCounts(&previous_sample.left_count, &previous_sample.right_count);
    pid_init(&steering_pid, STEERING_KP, STEERING_KI, STEERING_KD,
             0.0f, -steering_limit, steering_limit);
}

void Cascade_Task(void)
{
    SpeedSample sample;
    if (!timer_take_speed_sample(&sample)) {
        return;
    }

    // Unsigned subtraction also handles counter rollover.
    speed_window[window_index] = (SpeedWindowEntry){
        sample.sequence - previous_sample.sequence,
        sample.left_count - previous_sample.left_count,
        sample.right_count - previous_sample.right_count
    };
    previous_sample = sample;
    window_index = (window_index + 1U) % SPEED_WINDOW_SIZE;

    uint32_t total_periods = 0;
    uint32_t left_pulses = 0;
    uint32_t right_pulses = 0;
    for (uint8_t i = 0; i < SPEED_WINDOW_SIZE; ++i) {
        total_periods += speed_window[i].periods;
        left_pulses += speed_window[i].left_pulses;
        right_pulses += speed_window[i].right_pulses;
    }
    const float pulses_to_pps = (1000.0f / SPEED_SAMPLE_PERIOD_MS) / total_periods;

    float line_error;
    if (read_line_error(&line_error)) {
        // The PID target is zero; negate the measurement for a right-positive correction.
        const float turn = pid_calculate_positional(&steering_pid, -line_error);
        target_left = CRUISE_SPEED_PPS + turn;
        target_right = CRUISE_SPEED_PPS - turn;
    } else {
        pid_reset(&steering_pid);
        target_left = 0.0f;
        target_right = 0.0f;
    }

    PID_Task(left_pulses * pulses_to_pps, right_pulses * pulses_to_pps);
}
