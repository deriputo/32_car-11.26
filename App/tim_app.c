#include "tim_app.h"
#include "encoder_driver.h"
#include "tim.h"

static volatile SpeedSample latest_sample;
static uint32_t consumed_sequence;

void timer_init(void)
{
    // Discard any update flag set while the timer was configured.
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        uint32_t left_count;
        uint32_t right_count;
        Encoder_ReadCounts(&left_count, &right_count);
        latest_sample.left_count = left_count;
        latest_sample.right_count = right_count;
        ++latest_sample.sequence;
    }
}

bool timer_take_speed_sample(SpeedSample *sample)
{
    uint32_t sequence = latest_sample.sequence;
    if (sequence == consumed_sequence) {
        return false;
    }

    // Retry if TIM2 publishes a newer sample while the main loop is copying.
    do {
        sequence = latest_sample.sequence;
        sample->left_count = latest_sample.left_count;
        sample->right_count = latest_sample.right_count;
    } while (sequence != latest_sample.sequence);

    sample->sequence = sequence;
    consumed_sequence = sequence;
    return true;
}
