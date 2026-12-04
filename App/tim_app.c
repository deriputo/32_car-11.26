#include "tim_app.h"
#include "encoder_driver.h"
#include "tim.h"

// 中断写入最新的一组累计计数，主循环用样本编号识别更新。
static volatile SpeedSample latest_sample;
static uint32_t consumed_sequence;

void timer_init(void)
{
    // 清除初始化时留下的更新标志，从完整的 20 ms 周期开始采样。
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) {
        Error_Handler();
    }
}

// TIM2 中断只做计数快照。测速、滤波和 PID 在主循环执行。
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

    // 若读取期间中断写入了新样本，就重新读取，保证两路计数来自同一份快照。
    do {
        sequence = latest_sample.sequence;
        sample->left_count = latest_sample.left_count;
        sample->right_count = latest_sample.right_count;
    } while (sequence != latest_sample.sequence);

    sample->sequence = sequence;
    consumed_sequence = sequence;
    return true;
}
