#include "led_app.h"
#include "main.h"

static LedPattern current;
static bool pattern_complete;
static uint32_t started_ms;
static uint16_t displayed_pins;

static void show(bool left, bool right)
{
    const uint16_t left_pin = TURN_LED_SWAP_LR ? GPIO_PIN_15 : GPIO_PIN_14;
    const uint16_t right_pin = TURN_LED_SWAP_LR ? GPIO_PIN_14 : GPIO_PIN_15;
    const uint16_t all_pins = GPIO_PIN_14 | GPIO_PIN_15;
    const uint16_t on_pins = (left ? left_pin : 0U) | (right ? right_pin : 0U);
    if (on_pins != displayed_pins) {
        const uint16_t high = TURN_LED_ACTIVE_LEVEL == GPIO_PIN_SET ?
                              on_pins : all_pins ^ on_pins;
        GPIOC->BSRR = high | ((uint32_t)(all_pins ^ high) << 16);
        displayed_pins = on_pins;
    }
}

void LED_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // 先设输出数据，再把引脚设为输出，避免上电瞬间误亮。
    displayed_pins = UINT16_MAX;
    show(false, false);
    GPIO_InitTypeDef pins = {0};
    pins.Pin = GPIO_PIN_14 | GPIO_PIN_15;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &pins);
    current = LED_OFF;
    pattern_complete = false;
}

void LED_SetPattern(LedPattern pattern)
{
    current = pattern;
    pattern_complete = false;
    started_ms = HAL_GetTick();
    LED_Task();
}

bool LED_IsBusy(void)
{
    return current >= LED_TURN_LEFT && current < LED_PATTERN_COUNT;
}

bool LED_IsComplete(void)
{
    return pattern_complete;
}

void LED_Task(void)
{
    const uint32_t elapsed = HAL_GetTick() - started_ms;
    if (current == LED_BOTH_ON) {
        show(true, true);
        return;
    }
    if (current == LED_LINK_LOST) {
        const bool on = (elapsed / 200U) % 2U == 0U;
        show(on, on);
        return;
    }
    if (!LED_IsBusy()) {
        show(false, false);
        return;
    }

    const bool two_sides = current == LED_TASK_LEFT_FIRST || current == LED_TASK_RIGHT_FIRST;
    const uint32_t phase = elapsed / 500U;
    if (phase >= (two_sides ? 8U : 4U)) {
        current = LED_OFF;
        pattern_complete = true;
        show(false, false);
        return;
    }

    const bool on = phase % 2U == 0U;
    bool left = current == LED_TURN_LEFT || current == LED_FINISH;
    bool right = current == LED_TURN_RIGHT || current == LED_FINISH;
    if (two_sides) {
        left = (current == LED_TASK_LEFT_FIRST) == (phase < 4U);
        right = !left;
    }
    show(on && left, on && right);
}
