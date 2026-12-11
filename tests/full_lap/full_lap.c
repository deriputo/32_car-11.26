#include "main.h"
#include "usart.h"
#include "bt_app.h"
#include "led_app.h"
#include "sys_app.h"
#include "pid_app.h"
#include "tim_app.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>

GPIO_TypeDef fake_gpio;
static DMA_HandleTypeDef dma = {HAL_DMA_STATE_READY};
static UartRegisters regs;
UART_HandleTypeDef huart1 = {&dma, &regs, 0, HAL_UART_STATE_READY};
static uint32_t ms, priority;
static bool gpio_clock;
static uint8_t *receiving;
static const uint8_t *outgoing;
static uint16_t length;
static float left_motor, right_motor;
static unsigned drive_calls;
static SpeedSample sample;
static bool sample_pending;
uint8_t light[4];

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
void fixture_gpio_clock(void) { gpio_clock = true; }
void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *init)
{
    assert(gpio_clock && port == GPIOC);
    assert(init->Pin == (GPIO_PIN_14 | GPIO_PIN_15));
    assert(init->Mode == GPIO_MODE_OUTPUT_PP && init->Speed == GPIO_SPEED_FREQ_LOW);
}
uint32_t __get_BASEPRI(void) { return priority; }
void __set_BASEPRI_MAX(uint32_t saved) { priority = saved; }
void __set_BASEPRI(uint32_t saved) { priority = saved; }
void __DMB(void) {}
uint32_t HAL_GetTick(void) { return ms; }
int HAL_DMA_GetState(DMA_HandleTypeDef *d) { return d->state; }
uint32_t HAL_UART_GetError(UART_HandleTypeDef *u) { return u->error; }
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, const uint8_t *bytes, uint16_t len)
{
    assert(priority == 0x20 && u == &huart1 && !outgoing);
    outgoing = bytes;
    length = len;
    dma.state = 2;
    return HAL_OK;
}
int HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *target, uint16_t size)
{
    assert(u == &huart1 && size == 1 && u->RxState == HAL_UART_STATE_READY);
    receiving = target;
    u->RxState = HAL_UART_STATE_BUSY_RX;
    u->error = 0;
    return HAL_OK;
}
void motor_set_l(float value) { left_motor = value; ++drive_calls; }
void motor_set_r(float value) { right_motor = value; ++drive_calls; }
void motor_break(void) { left_motor = right_motor = 0; }
void light_read(void) {}
void Encoder_ReadCounts(uint32_t *left, uint32_t *right) { *left = *right = 0; }
bool timer_take_speed_sample(SpeedSample *out)
{
    if (!sample_pending) return false;
    *out = sample;
    sample_pending = false;
    return true;
}
static unsigned done_frames, final_stage_frames, task_frames;
static void drain(void)
{
    while (outgoing) {
        const char done[] = "$ACK,AUTO1,DONE*", stage[] = "$ACK,STG1,7*";
        if (length >= sizeof done - 1 && !memcmp(outgoing, done, sizeof done - 1)) ++done_frames;
        if (length >= sizeof stage - 1 && !memcmp(outgoing, stage, sizeof stage - 1)) ++final_stage_frames;
        const char task[] = "$ACK,TASK,";
        if (length >= sizeof task - 1 && !memcmp(outgoing, task, sizeof task - 1)) ++task_frames;
        outgoing = NULL;
        dma.state = HAL_DMA_STATE_READY;
        HAL_UART_TxCpltCallback(&huart1);
    }
}
static void feed(const char *commands)
{
    while (*commands) {
        assert(receiving && huart1.RxState == HAL_UART_STATE_BUSY_RX);
        *receiving = (unsigned char)*commands++;
        huart1.RxState = HAL_UART_STATE_READY;
        HAL_UART_RxCpltCallback(&huart1);
    }
}
static void command(const char *commands)
{
    feed(commands);
    SYS_Task();
    drain();
}

// 记录任务输出供断言，所有采样均经真实 PID_Task 和 BT_ApplyDrive。
#define MISSION_UpdateAuto1 mission_update_impl
#include "mission_app.c"
#undef MISSION_UpdateAuto1
static MissionSample trace;
static MissionOutput actual;
MissionOutput MISSION_UpdateAuto1(const MissionSample *input)
{
    trace = *input;
    actual = mission_update_impl(input);
    return actual;
}

static unsigned next_periods = 1U;
static MissionOutput observe_raw(uint8_t levels, uint32_t dl, uint32_t dr)
{
    for (unsigned i = 0; i < 4; ++i) light[i] = (levels >> i) & 1U;
    ms += 20 * next_periods;
    sample.sequence += next_periods;
    next_periods = 1U;
    sample.left_count += dl;
    sample.right_count += dr;
    sample_pending = true;
    const unsigned before = drive_calls;
    PID_Task();
    assert(!sample_pending);
    if (actual.drive == MISSION_BRAKE) {
        assert(drive_calls == before + 2 && left_motor == 0 && right_motor == 0);
        assert(target_left == 0 && target_right == 0);
    }
    BT_ServiceLed();
    drain();
    return actual;
}

// Course masks use bit 0 for the physical left and 1 for black. GPIO is active low.
static MissionOutput observe(uint8_t mask, uint32_t dl, uint32_t dr)
{
    return observe_raw(mask ^ 0x0FU, dl, dr);
}

static void assert_lights(bool left, bool right)
{
    const uint32_t pins[] = {GPIO_PIN_14, GPIO_PIN_15};
    const bool on[] = {TURN_LED_SWAP_LR ? right : left, TURN_LED_SWAP_LR ? left : right};
    for (unsigned i = 0; i < 2; ++i) {
        const bool high = on[i] == (TURN_LED_ACTIVE_LEVEL == GPIO_PIN_SET);
        // BSRR 低 16 位拉高，高 16 位拉低；同一引脚应只写其中一位。
        assert((fake_gpio.BSRR & (pins[i] | (pins[i] << 16))) ==
               (high ? pins[i] : pins[i] << 16));
    }
}

static void assert_off(void)
{
    assert_lights(false, false);
}

static void assert_turn_light(bool right)
{
    assert_lights(!right, right);
}

static void read_expected_stage_command(unsigned stage)
{
    char line[32], ack[32];
    snprintf(line, sizeof line, "TEST,STAGE,%u\n", stage);
    snprintf(ack, sizeof ack, "$ACK,TEST,STAGE,%u*", stage);
    feed(line);
    SYS_Task();
    assert(outgoing && length >= strlen(ack) && !memcmp(outgoing, ack, strlen(ack)));
    drain();
}

static void enter_with_mask(MissionState state, uint8_t mask)
{
    command("MODE,IDLE\n");
    if (state != TRK_START_TO_DASH) read_expected_stage_command(state);
    command("MODE,AUTO1\n");
    assert(mission.state == state);
    trace = (MissionSample){0};
    observe(mask, 0, 0);
    assert_off();
}

static void enter(MissionState state)
{
    enter_with_mask(state, 6U);
}

static void lose_line(void)
{
    observe(0, 0, 0);
    observe(0, 0, 0);
}

static void lose_line_to_recover(void)
{
    for (unsigned tick = 1; tick < LINE_LOST_TICKS; ++tick) {
        assert(observe(0, 0, 0).drive == MISSION_TRACK);
        assert(!mission.recovering && !MOTION_IsActive());
    }
    assert(observe(0, 0, 0).drive == MISSION_WHEELS);
    assert(mission.recovering && MOTION_IsActive());
}

static void short_outer_white_gaps(void)
{
    const MissionState stages[] = {TRK_START_TO_DASH, TRK_S_CURVE, TRK_TASK_CODE};
    const uint8_t edges[][2] = {{0x01U, 0x02U}, {0x08U, 0x04U}};
    for (unsigned i = 0; i < sizeof stages / sizeof stages[0]; ++i) {
        for (unsigned side = 0; side < sizeof edges / sizeof edges[0]; ++side) {
            enter(stages[i]);
            const uint32_t distance = stages[i] == TRK_START_TO_DASH
                ? (uint32_t)ceilf(60.0f * WHEEL_PULSES_PER_CM) : 1U;
            assert(observe(edges[side][0], distance, distance).drive == MISSION_TRACK);
            const float left = target_left, right = target_right;
            for (unsigned tick = 0; tick < 2U; ++tick) {
                assert(observe(0, 1, 1).drive == MISSION_TRACK);
                assert(target_left == left && target_right == right && !MOTION_IsActive());
            }
            assert(observe(edges[side][1], 1, 1).drive == MISSION_TRACK);
            assert(mission.state == stages[i] && !mission.recovering && !MOTION_IsActive());
            assert(observe(edges[side][0], 1, 1).drive == MISSION_TRACK);
            lose_line_to_recover();
            assert(mission.state == stages[i]);
            assert(target_left == (side == 0U ? 0.0f : MOTION_PIVOT_PPS));
            assert(target_right == (side == 0U ? MOTION_PIVOT_PPS : 0.0f));
        }
    }
    puts("PASS bottom dash, S curve and task: short gaps hold steering; four whites start directional recovery");
}

static void wheel_restart_after_brake(void)
{
    // Run before any nonzero encoder samples so the speed window reads zero.
    enter(TRK_S_CURVE);
    assert(left_motor > 0.0f);
    observe(0x01U, 0, 0);
    assert(target_left == 0.0f && left_motor == 0.0f);

    lose_line_to_recover();
    assert(mission.recovering && target_left == 0.0f && left_motor == 0.0f);
    const MissionOutput captured = observe(0x06U, 0, 0);
    assert(captured.drive == MISSION_TRACK && captured.reset_steering);
    assert(target_left == 35.0f && left_motor > 45.0f);
    puts("PASS wheel restart: zero PWM while braking, above 45% on first 35 pps sample");
}

static void sharp_s_recovery(void)
{
    const uint32_t limit = (uint32_t)ceilf(
        CORNER_MAX_DEG * 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
    const uint32_t late_capture = (uint32_t)ceilf(
        145.0f * 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
    assert(late_capture + 1U < limit);

    enter(TRK_S_CURVE);
    observe(0x01U, 0, 0);
    assert(target_left == 0.0f && left_motor == 0.0f && target_right == 40.0f);
    observe(0x01U, 0, 0);
    assert(target_left == 0.0f && left_motor == 0.0f && target_right == 40.0f);
    lose_line_to_recover();
    observe(0x01U, 0, late_capture);
    assert(mission.recovering && MOTION_IsActive()); // An outer-only hit is not capture.
    const MissionOutput caught = observe(0x02U, 0, 1);
    assert(caught.drive == MISSION_TRACK && caught.reset_steering);
    assert(mission.state == TRK_S_CURVE && !mission.recovering);

    enter(TRK_S_CURVE);
    observe(0x08U, 0, 0);
    assert(target_right == 0.0f && right_motor == 0.0f && target_left == 40.0f);
    observe(0x08U, 0, 0);
    assert(target_right == 0.0f && right_motor == 0.0f && target_left == 40.0f);
    lose_line_to_recover();
    observe(0, limit - 1U, 0);
    assert(mission.recovering && MOTION_IsActive());
    assert(observe(0, 1, 0).drive == MISSION_BRAKE);
    assert(mission.state == TRK_FAULT && !MOTION_IsActive());

    enter(TRK_S_CURVE);
    observe(0x01U, 0, 0);
    lose_line_to_recover();
    const MissionOutput immediate = observe(0x06U, 0, 0);
    assert(immediate.drive == MISSION_TRACK && immediate.reset_steering);
    assert(mission.state == TRK_S_CURVE && !mission.recovering);
    assert(MOTION_GetResult() == MOTION_LINE);
    puts("PASS sharp S bend: inner-wheel brake on both samples, immediate and late capture, angle limit");
}

static void cross_dash(void)
{
    const unsigned white_samples = trace.mask == 0x06U ? 1U : SINGLE_CENTER_WHITE_TICKS;
    for (unsigned tick = 1; tick < white_samples; ++tick)
        assert(observe(0, 0, 0).drive == MISSION_TRACK && !mission.gliding);
    observe(0, 0, 0);
    assert(mission.state == TRK_START_TO_DASH && actual.drive == MISSION_WHEELS);
    for (unsigned i = 0; i < 12; ++i)
        assert(observe(0, 1, 1).drive == MISSION_WHEELS && !MOTION_IsActive());
    MissionOutput out = observe(2, 0, 0);
    assert(out.drive == MISSION_TRACK && out.reset_steering);
}

static void through_curve(bool narrow)
{
    for (unsigned i = 0; i < 8; ++i) {
        observe(3, 8, i < 2 ? 10 : 9);
        assert(trace.line_error == -2.0f);
        lose_line();
        assert(mission.state == TRK_CROSS_CURVE_GAP);
        const MissionOutput captured = observe(narrow ? 2 : 6, 4, 7);
        assert(captured.drive == MISSION_WHEELS && !captured.reset_steering);
        assert(target_left == (narrow ? 19.0f : 28.0f) * CURVE_SPEED_SCALE);
        assert(target_right == (narrow ? 32.0f : 30.0f) * CURVE_SPEED_SCALE);
    }
    assert(observe(6, 17, 17).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CURVE_DASH);
    const MissionOutput out = observe(6, 1, 1);
    assert(mission.state == TRK_RIGHT_FIND_SIGN);
    assert(out.drive == MISSION_TRACK && out.reset_steering);
}

static void assert_speed(MissionOutput out, float speed)
{
    assert(out.drive == MISSION_WHEELS && !out.wheels.direct_pwm);
    assert(out.wheels.left == speed && out.wheels.right == speed);
}

static void see_sign(const TurnPlan *plan)
{
    observe(6, 5, 5);
    assert_speed(observe(15, 0, 0), SIGN_CRUISE_PPS);
    assert(mission.state == plan->first);
    assert(observe(15, 0, 0).drive == MISSION_BRAKE);
    assert(mission.state == plan->first + TURN_SETTLE);
    assert_off();
}

static void settle(const TurnPlan *plan)
{
    for (unsigned i = 1; i <= 10; ++i) {
        assert(observe(15, 0, 0).drive == MISSION_BRAKE);
        assert(mission.state == plan->first + (i < 10 ? TURN_SETTLE : TURN_FLASH));
        if (i < 10) assert_off();
    }
    assert_turn_light(plan->right);
}

static void skewed_left_sign(void)
{
    const TurnPlan *plan = &turn_plans[1];
    enter(plan->first);
    assert(observe(0x07U, 0, 0).drive == MISSION_TRACK);
    assert(observe(0x07U, 0, 0).drive == MISSION_TRACK);
    const uint32_t gate = (uint32_t)ceilf(plan->sign_min_cm * WHEEL_PULSES_PER_CM);
    observe(0x06U, gate, gate);

    const uint8_t line_masks[] = {0x03U, 0x0CU, 0x06U};
    for (unsigned i = 0; i < sizeof line_masks; ++i) {
        assert(observe(line_masks[i], 0, 0).drive == MISSION_TRACK);
        assert(observe(line_masks[i], 0, 0).drive == MISSION_TRACK);
        assert(mission.state == TRK_LEFT1_FIND_SIGN && mission.turn_streak == 0U);
    }

    assert_speed(observe(0x07U, 0, 0), SIGN_CRUISE_PPS);
    assert(observe(0x07U, 0, 0).drive == MISSION_BRAKE);
    assert(mission.state == TRK_LEFT1_SETTLE);
    assert_off();
    settle(plan);
    assert(mission.state == TRK_LEFT1_FLASH);
    puts("PASS skewed left sign after distance gate, with ordinary masks rejected");
}

static void flash_and_clear(const TurnPlan *plan)
{
    for (unsigned i = 1; i <= 100; ++i) {
        const MissionOutput out = observe(15, 0, 0);
        assert(out.drive == MISSION_BRAKE); // 第 100 拍末尾 LED_Task 才结束序列
        assert(mission.state == plan->first + TURN_FLASH);
        if (i == 25 || i == 75 || i == 100) assert_off();
        if (i == 50) assert_turn_light(plan->right);
    }
    assert(LED_IsComplete());
    assert_speed(observe(15, 0, 0), SIGN_CLEAR_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER);
    assert_off();
}

static void stage_cruise_limits(void)
{
    const MissionState defaults[] = {TRK_START_TO_DASH, TRK_S_CURVE};
    for (unsigned i = 0; i < sizeof defaults / sizeof defaults[0]; ++i) {
        enter(defaults[i]);
        assert(actual.cruise_pps == 0.0f && target_left == 35.0f && target_right == 35.0f);
        assert(observe(0x0FU, 0, 0).drive == MISSION_TRACK);
        assert(target_left == 35.0f && target_right == 35.0f);
        assert(observe(0x02U, 0, 0).drive == MISSION_TRACK);
        assert(target_left == 14.0f && target_right == 46.0f); // 首次偏差 -1，P、D 合计 16 pps。
    }

    enter(TRK_TASK_CODE);
    assert(actual.drive == MISSION_TRACK && actual.cruise_pps == TASK_CRUISE_PPS);
    assert(target_left == TASK_CRUISE_PPS && target_right == TASK_CRUISE_PPS);
    assert_speed(observe(0, 0, 0), TASK_CRUISE_PPS);

    for (unsigned i = 0; i < sizeof turn_plans / sizeof turn_plans[0]; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        enter(plan->first);
        assert(actual.drive == MISSION_TRACK && actual.cruise_pps == SIGN_CRUISE_PPS);
        assert(target_left == SIGN_CRUISE_PPS && target_right == SIGN_CRUISE_PPS);
        assert_speed(observe(0, 0, 0), SIGN_CRUISE_PPS);
        assert(observe(0x0FU, 0, 0).drive == MISSION_TRACK); // 未达标志识别里程
        assert(target_left == SIGN_CRUISE_PPS && target_right == SIGN_CRUISE_PPS);

        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);
        assert(observe(0x06U, 1, 1).drive == MISSION_TRACK);
        assert(actual.cruise_pps == 0.0f && target_left == 35.0f && target_right == 35.0f);
    }

    const struct {
        MissionState stage;
        float min_cm;
    } gated[] = {
        {TRK_ISLAND1_FIND, ISLAND1_MIN_CM},
        {TRK_ISLAND2_FIND, ISLAND2_MIN_CM},
        {TRK_FIND_FINISH, FINISH_MIN_CM},
    };
    const uint32_t calm = (uint32_t)ceilf(10.0f * WHEEL_PULSES_PER_CM);
    for (unsigned i = 0; i < sizeof gated / sizeof gated[0]; ++i) {
        enter(gated[i].stage);
        const uint32_t gate = (uint32_t)ceilf(gated[i].min_cm * WHEEL_PULSES_PER_CM);
        assert(actual.drive == MISSION_TRACK && actual.cruise_pps == SIGN_CRUISE_PPS);
        assert(target_left == SIGN_CRUISE_PPS && target_right == SIGN_CRUISE_PPS);
        if (gate > calm) {
            assert(observe(0x06U, calm - 1U, calm - 1U).cruise_pps == SIGN_CRUISE_PPS);
            assert(target_left == SIGN_CRUISE_PPS && target_right == SIGN_CRUISE_PPS);
            assert_speed(observe(0, 0, 0), SIGN_CRUISE_PPS);
            assert_speed(observe(0, 1, 1), CENTER_WHITE_PPS);
            assert(observe(0x06U, 0, 0).cruise_pps == 0.0f);
            assert(target_left == 35.0f && target_right == 35.0f);
            const uint32_t before_gate = gate - calm - 1U;
            assert(observe(0x06U, before_gate, before_gate).cruise_pps == 0.0f);
            assert(target_left == 35.0f && target_right == 35.0f);
            assert_speed(observe(0, 0, 0), CENTER_WHITE_PPS);
            assert(observe(0x06U, 1, 1).reset_steering);
        }
        assert(actual.drive == MISSION_TRACK && actual.cruise_pps == SIGN_CRUISE_PPS);
        assert(target_left == SIGN_CRUISE_PPS && target_right == SIGN_CRUISE_PPS);
        assert_speed(observe(0, 0, 0), SIGN_CRUISE_PPS);
    }
    puts("PASS stage cruise caps and glide speed at distance gates");
}

static void start_corner(const TurnPlan *plan, bool narrow_line)
{
    const uint8_t side = plan->right ? RIGHT_90_MASK_WIDE : LEFT_90_MASK_WIDE;
    const uint32_t clear = (uint32_t)ceilf(SIGN_CLEAR_CM * WHEEL_PULSES_PER_CM);
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());
    if (narrow_line) {
        assert_speed(observe(0, clear - 3U, clear - 3U), SIGN_CLEAR_PPS);
        assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
        assert(!mission.sign_center_seen && !mission.corner_candidate); // 仅门槛后的全白计数
        next_periods = 2;
        observe(0, 0, 0);
        assert(!mission.sign_center_seen);
        assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
        assert(mission.sign_center_seen && !mission.corner_candidate && !MOTION_IsActive());
    } else {
        assert(observe(6, clear - 2U, clear - 2U).reset_steering);
    }
    assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER);
    assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
    assert(mission.state == plan->first + TURN_ADVANCE);
    MissionOutput out = observe(0, 2, 2);
    assert(mission.state == plan->first + TURN_PIVOT);
    assert(out.drive == MISSION_WHEELS);
    const float pivot_pps = plan->first == TRK_LEFT2_FIND_SIGN ? 28.0f : 38.0f;
    assert(out.wheels.left == (plan->right ? pivot_pps : 0.0f));
    assert(out.wheels.right == (plan->right ? 0.0f : pivot_pps));
    assert(target_left == out.wheels.left && target_right == out.wheels.right);
    assert_off();
}

static void finish_corner(const TurnPlan *plan)
{
    const MissionOutput out = observe(6, plan->right ? 21 : 0, plan->right ? 0 : 21);
    assert(mission.state == plan->next && !MOTION_IsActive());
    assert(out.drive == MISSION_TRACK && out.reset_steering);
    assert_off();
}

// Encoder increments span the confirmed leading and trailing edges.
static void task_bar(uint8_t mask, unsigned ticks, unsigned pulses_per_tick)
{
    for (unsigned i = 0; i < ticks; ++i)
        assert_speed(observe(mask, pulses_per_tick, pulses_per_tick), TASK_STRIPE_PPS);
    assert_speed(observe(6, pulses_per_tick, pulses_per_tick), TASK_STRIPE_PPS);
    MissionOutput out = observe(6, pulses_per_tick, pulses_per_tick);
    assert(out.drive == MISSION_TRACK && out.reset_steering);
}

static void task_fault(unsigned before)
{
    assert(mission.state == TRK_FAULT && saved_task_code == 0 && task_frames == before);
}

static void task_mask_ratios(void)
{
    for (uint8_t code = 1U; code <= 2U; ++code) {
        const unsigned before = task_frames;
        enter(TRK_TASK_CODE);
        const uint8_t first = code == 1U ? 0x0FU : 0x07U;
        task_bar(first, 2, 1);
        assert(mission.task.width_pulses[0] == 4U && mission.task.width_ticks[0] == 2U);

        observe(code == 1U ? 0x07U : 0x0FU, 1, 1);
        observe(code == 1U ? 0x0EU : 0x0FU, 1, 1);
        observe(0x01U, 1, 1);
        observe(0x01U, 1, 1);
        assert(mission.task.width_pulses[1] == 4U && mission.task.width_ticks[1] == 2U);
        assert(mission.task.bar_ticks[0] == 2U && mission.task.bar_ticks[1] == 2U);
        assert(mission.task.full_ticks[0] == (code == 1U ? 2U : 0U));
        assert(mission.task.full_ticks[1] == (code == 1U ? 0U : 2U));
        assert(observe(0x06U, 0, 0).reset_steering);
        assert(mission.state == TRK_CURVE_DASH && saved_task_code == code && task_frames == before + 1U);
    }

    const unsigned before = task_frames;
    enter(TRK_TASK_CODE);
    observe(0x0FU, 0, 0); // 未确认的一拍全黑不能计入下一次候选。
    observe(0x06U, 0, 0);
    assert(mission.task.bar_ticks[0] == 0U && mission.task.full_ticks[0] == 0U);
    observe(0x07U, 1, 1);
    observe(0x0EU, 1, 1);
    next_periods = 2;
    observe(0x0FU, 1, 1);
    observe(0x0EU, 1, 1);
    observe(0x06U, 1, 1);
    observe(0x06U, 1, 1);
    assert(mission.task.bar_ticks[0] == 5U && mission.task.full_ticks[0] == 2U);
    observe(0x0FU, 1, 1);
    observe(0x07U, 1, 1);
    observe(0x0FU, 1, 1);
    observe(0x01U, 1, 1);
    observe(0x01U, 1, 1);
    assert(mission.task.bar_ticks[1] == 3U && mission.task.full_ticks[1] == 2U);
    observe(0x06U, 0, 0);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2 && task_frames == before + 1U);
    puts("PASS equal-width task codes, canceled candidates, and weighted black ratios");
}

static void task_noise_and_width(void)
{
    unsigned before = task_frames;
    const uint8_t sway[] = {3, 3, 6, 6, 12, 12, 6, 6};
    for (unsigned step = 0; step <= 1; ++step) {
        enter(TRK_TASK_CODE);
        for (unsigned i = 0; i < sizeof sway; ++i) {
            assert(observe(sway[i], step, step).drive == MISSION_TRACK);
            assert(!mission.task.on_bar && !mission.task.completed && !mission.task.streak);
        }
        assert(task_frames == before);
    }
    for (unsigned col = 0; col < 2; ++col) {
        enter(TRK_TASK_CODE);
        if (col) task_bar(15, 2, 1);
        observe(15, 0, 0);
        observe(15, 0, 0);
        observe(1, 0, 0);
        assert(mission.state == TRK_TASK_CODE);
        observe(1, 0, 0);
        task_fault(before);
    }

    enter(TRK_TASK_CODE);
    observe(5, 5, 5);
    observe(5, 2, 1);
    observe(6, 0, 1);
    observe(6, 0, 0);
    observe(10, 3, 3);
    observe(10, 0, 0);
    observe(1, 1, 1);
    observe(1, 1, 0);
    assert(mission.task.width_pulses[0] == 4 && mission.task.width_pulses[1] == 2);
    assert(mission.task.width_ticks[0] == 2 && mission.task.width_ticks[1] == 2);
    assert(task_frames == before);
    assert(observe(6, 0, 0).reset_steering);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2 && task_frames == before + 1);

    for (unsigned code = 1; code <= 2; ++code) {
        before = task_frames;
        enter(TRK_TASK_CODE);
        task_bar(0x0FU, 2, code == 1U ? 1U : 2U);
        task_bar(0x0FU, 2, code == 1U ? 2U : 1U);
        assert(mission.state == TRK_CURVE_DASH && saved_task_code == (int)code);
        assert(task_frames == before + 1U);
    }
    puts("PASS equal full-black ratios: thin-to-wide reports 1, wide-to-thin reports 2");
}

// 首列首拍为窗口零点，确认离开时每轮累计前进 3 脉冲。
static void first_column(void)
{
    enter(TRK_TASK_CODE);
    task_bar(15, 2, 1);
}

static void task_windows(void)
{
    unsigned before = task_frames;
    const uint32_t search_limit = (uint32_t)(TASK_SEARCH_MAX_CM * WHEEL_PULSES_PER_CM);
    enter(TRK_TASK_CODE);
    for (uint32_t pulse = 0; pulse < search_limit; ++pulse)
        assert(observe(6, 1, 1).drive == MISSION_TRACK);
    assert(mission.state == TRK_TASK_CODE && task_frames == before);
    const MissionOutput fallback = observe(6, 1, 1);
    assert(fallback.drive == MISSION_TRACK && fallback.reset_steering && fallback.cruise_pps == 0.0f);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == TASK_FALLBACK_CODE);
    assert(task_frames == before + 1U);
    before = task_frames;

    enter(TRK_TASK_CODE);
    uint32_t search_l = mission.mark_l, search_r = mission.mark_r;
    observe(15, search_limit, search_limit);
    uint32_t origin_l = trace.left, origin_r = trace.right;
    observe(15, 1, 1);
    assert(mission.task.on_bar && mission.mark_l == search_l && mission.mark_r == search_r);
    assert(mission.task.col1_l == origin_l && mission.task.col1_r == origin_r);
    assert(mission.task.bar_l == origin_l && mission.task.bar_r == origin_r && task_frames == before);

    first_column();
    search_l = mission.mark_l;
    search_r = mission.mark_r;
    assert(observe(6, 12, 13).drive == MISSION_TRACK); // 15.5 cm since the isolated stripe.
    assert(mission.task.completed == 0U && mission.task.streak == 0U);
    assert(mission.mark_l == search_l && mission.mark_r == search_r && task_frames == before);
    task_bar(15, 4, 1);
    task_bar(7, 2, 1);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1U);
    before = task_frames;

    first_column();
    observe(15, 11, 12);
    assert(observe(6, 1, 1).drive == MISSION_TRACK);
    assert(mission.task.completed == 0U && mission.task.streak == 0U);

    first_column();
    observe(15, 12, 13);
    assert(mission.task.completed == 0U && !mission.task.on_bar && mission.task.streak == 1U);
    origin_l = trace.left;
    origin_r = trace.right;
    observe(15, 1, 1);
    assert(mission.task.on_bar && mission.task.col1_l == origin_l && mission.task.col1_r == origin_r);

    first_column();
    observe(15, 12, 12);
    next_periods = 2;
    observe(15, 1, 1);
    assert(mission.task.completed == 0U && !mission.task.on_bar && mission.task.streak == 1U);
    assert(mission.task.edge_l == trace.left && mission.task.edge_r == trace.right);

    first_column();
    observe(6, 13, 13);
    assert(mission.task.completed == 0U && task_frames == before);
    for (uint32_t pulse = trace.left - mission.mark_l; pulse < search_limit; ++pulse)
        assert(observe(6, 1, 1).drive == MISSION_TRACK);
    assert(observe(15, 1, 1).reset_steering);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == TASK_FALLBACK_CODE);
    assert(task_frames == before + 1U);
    before = task_frames;

    for (unsigned extra = 0; extra <= 1; ++extra) {
        before = task_frames;
        first_column();
        observe(15, 12, 12);
        origin_l = trace.left;
        origin_r = trace.right;
        observe(15, 1, 1);
        assert(mission.task.on_bar && mission.task.bar_l == origin_l && mission.task.bar_r == origin_r);
        assert(task_frames == before);
        observe(6, 8, 9); // 24.5 cm
        assert(mission.state == TRK_TASK_CODE);
        observe(6, 1, extra); // 25.0 / 25.5 cm
        if (extra) task_fault(before);
        else assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1);
    }
}

static void task_fallbacks(void)
{
    const uint32_t gate = (uint32_t)ceilf(TASK_FALLBACK_MIN_CM * WHEEL_PULSES_PER_CM);
    const unsigned before = task_frames;
    const uint32_t window = (uint32_t)ceilf(TASK_CODE_WINDOW_CM * WHEEL_PULSES_PER_CM);

    enter(TRK_TASK_CODE);
    observe(0x06U, gate - 2U, gate - 2U);
    task_bar(0x0FU, 2, 1);
    assert(mission.task.col1_search_cm == TASK_FALLBACK_MIN_CM - 1.0f);
    observe(0x06U, window - 2U, window - 2U);
    assert(mission.state == TRK_TASK_CODE && mission.task.completed == 0U && task_frames == before);

    enter(TRK_TASK_CODE);
    observe(0x06U, gate - 1U, gate - 1U);
    task_bar(0x0FU, 2, 1);
    assert(mission.task.col1_search_cm == TASK_FALLBACK_MIN_CM);
    observe(0x06U, window - 3U, window - 3U);
    assert(mission.state == TRK_TASK_CODE && task_frames == before);
    const MissionOutput missed_second = observe(0x06U, 1, 1);
    assert(missed_second.drive == MISSION_TRACK && missed_second.reset_steering);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == TASK_FALLBACK_CODE);
    assert(mission.mark_l == trace.left && mission.mark_r == trace.right && task_frames == before + 1U);

    enter(TRK_TASK_CODE);
    const uint32_t gap = (uint32_t)ceilf(TASK_GAP_FALLBACK_CM * WHEEL_PULSES_PER_CM);
    observe(0x06U, gate - gap - 1U, gate - gap - 1U);
    assert_speed(observe(0, 0, 0), TASK_CRUISE_PPS);
    assert_speed(observe(0, gap, gap), TASK_CRUISE_PPS);
    assert(mission.state == TRK_TASK_CODE && task_frames == before + 1U);
    observe(0x06U, 1, 1);
    assert_speed(observe(0, 0, 0), TASK_CRUISE_PPS);
    assert_speed(observe(0, gap - 1U, gap - 1U), TASK_CRUISE_PPS);
    assert(mission.state == TRK_TASK_CODE && !MOTION_IsActive());

    const MissionOutput cross_gap = observe(0, 1, 1);
    assert(cross_gap.drive == MISSION_WHEELS && MOTION_IsActive());
    assert(mission.state == TRK_CROSS_CURVE_GAP && !mission.curve_arc_tightened);
    assert(target_right == CURVE_DASH_OUTER_PPS && target_left > 0.0f && target_left < target_right);
    assert(mission.mark_l == trace.left && mission.mark_r == trace.right);
    assert(saved_task_code == TASK_FALLBACK_CODE && task_frames == before + 2U);
    assert(observe(0x06U, 1, 1).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CURVE_DASH && MOTION_GetResult() == MOTION_LINE);
    assert(task_frames == before + 2U);
    puts("PASS late missing second stripe and unmarked gap fallbacks");
}

static void task_third_column(void)
{
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        unsigned before = task_frames;
        first_column();
        observe(15, 1, 1);
        observe(15, 1, 1);
        observe(1, 1, 1);
        observe(1, 1, 1);
        assert(mission.task.completed == 2 && task_frames == before);
        observe(9, 0, 0);
        if (scenario == 0) {
            observe(5, 0, 0);
            task_fault(before);
        } else {
            if (scenario == 2) {
                observe(1, 0, 0);
                observe(5, 0, 0);
            }
            observe(6, 0, 0);
            assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1);
        }
    }
}

static void task_boundaries(void)
{
    unsigned before = task_frames;
    enter(TRK_TASK_CODE);
    task_bar(11, 2, 2);             // 4 pulses/wheel in 2 ticks
    assert_speed(observe(13, 0, 0), TASK_STRIPE_PPS);
    assert_speed(observe(13, 1, 1), TASK_STRIPE_PPS);
    assert_speed(observe(13, 0, 0), TASK_STRIPE_PPS);
    assert_speed(observe(13, 1, 1), TASK_STRIPE_PPS);
    assert_speed(observe(6, 0, 0), TASK_STRIPE_PPS);
    observe(6, 1, 1);               // 2 pulses/wheel in 4 ticks
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2 && task_frames == before + 1);
    before = task_frames;

    enter(TRK_TASK_CODE);
    for (unsigned i = 0; i < 4; ++i) {
        assert(observe(1, 1, 1).drive == MISSION_TRACK);
        assert(observe(1, 1, 1).drive == MISSION_TRACK);
        assert(observe(8, 1, 1).drive == MISSION_TRACK);
        assert(observe(8, 1, 1).drive == MISSION_TRACK);
    }
    assert(observe(6, (unsigned)TASK_SEARCH_MAX_CM, (unsigned)TASK_SEARCH_MAX_CM).reset_steering);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == TASK_FALLBACK_CODE);
    assert(task_frames == before + 1U);
    before = task_frames;

    enter(TRK_TASK_CODE);
    task_bar(14, 2, 1);
    observe(6, 36, 36);
    task_fault(before);

    enter(TRK_TASK_CODE);
    task_bar(7, 2, 2);
    task_bar(14, 4, 1);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1);
}

static void front_seven(unsigned code, bool narrow)
{
    const unsigned before = task_frames;
    enter_with_mask(TRK_START_TO_DASH, narrow ? 0 : 6);
    if (narrow) {
        observe(0, 2, 2);
        assert(observe(2, 1, 0).reset_steering);
    }
    observe(narrow ? 2 : 6, 55, 55);
    cross_dash();
    observe(6, 5, 5);
    cross_dash();
    while (distance_from(&trace, mission.mark_l, mission.mark_r) < START_TO_S_CURVE_CM - 1.0f)
        observe(narrow && sample.sequence % 8U != 0U ? 0 : 2, 1, 1);
    observe(0, 1, 1); // 正在过里程门槛；全白保持在底边阶段
    assert(mission.state == TRK_START_TO_DASH);
    observe(narrow ? 4 : 6, 0, 0);
    assert(mission.state == TRK_S_CURVE);
    const uint32_t s_gate = (uint32_t)ceilf(S_CURVE_MIN_CM * WHEEL_PULSES_PER_CM);
    for (uint32_t i = 1; i < s_gate; ++i) {
        uint8_t mask = narrow ? (i % 6U == 0U ? 2U : 0U) : 6U;
        if (i == 100U || i == 101U) mask = 0x0EU;
        if (i >= 145U && i <= 155U) mask = 0x08U; // S 弯出口右拐仍按 S 弯处理。
        observe(mask, 1, 1);
        assert(mission.state == TRK_S_CURVE);
    }
    observe(narrow ? 4 : 6, 1, 1);
    assert(mission.state == TRK_TASK_CODE);
    task_bar(code == 1 ? 0x0FU : 0x07U, 3, 1);
    const uint8_t second_mask = code == 1 ? 0x0EU : 0x0FU;
    if (narrow) {
        for (unsigned i = 0; i < 3U; ++i)
            assert_speed(observe(second_mask, 1, 1), TASK_STRIPE_PPS);
        for (unsigned i = 0; i < 6; ++i) observe(0, 1, 1);
    } else {
        task_bar(second_mask, 3, 1);
    }
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == (int)code && task_frames == before + 1);
    through_curve(narrow);
    for (unsigned i = 0; i < 3; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);
        start_corner(plan, narrow);
        finish_corner(plan);
    }
    assert(mission.state == TRK_ISLAND1_FIND);
}

static void test_marker_guard(void)
{
    const TurnPlan *plan = &turn_plans[0];
    const uint32_t clear = (uint32_t)ceilf(12.0f * WHEEL_PULSES_PER_CM);
    const uint32_t clear_max = (uint32_t)ceilf(20.0f * WHEEL_PULSES_PER_CM);
    enter(plan->first);
    see_sign(plan);
    settle(plan);
    flash_and_clear(plan);
    // 标志后沿的单边掩码跨过 12 cm，看到中心线前仍须直行。
    const uint8_t side = RIGHT_90_MASK_WIDE;
    assert_speed(observe(side, clear - 2U, clear - 2U), SIGN_CLEAR_PPS);
    for (unsigned tick = 0; tick < 3U; ++tick) {
        assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
        assert(mission.state == TRK_RIGHT_FIND_CORNER && !mission.corner_candidate && !MOTION_IsActive());
    }
    assert(observe(0x06U, 1, 1).reset_steering && mission.sign_center_seen);
    assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
    assert(mission.state == TRK_RIGHT_FIND_CORNER);
    next_periods = 2;
    observe(side, 1, 1);
    assert(mission.state == TRK_RIGHT_FIND_CORNER);
    observe(side, 1, 1);
    assert(mission.state == TRK_RIGHT_ADVANCE);

    enter(plan->first);
    see_sign(plan);
    settle(plan);
    flash_and_clear(plan);
    assert_speed(observe(side, clear_max - 1U, clear_max - 1U), SIGN_CLEAR_PPS);
    assert(mission.state == TRK_RIGHT_FIND_CORNER && !mission.sign_center_seen);
    assert(observe(side, 1, 1).drive == MISSION_BRAKE);
    assert(mission.state == TRK_FAULT);
    puts("PASS marker tail across 12 cm gate, center unlock, and 20 cm clearance limit");
}

static void test_marker_single_sensor(void)
{
    const uint32_t clear = (uint32_t)ceilf(SIGN_CLEAR_CM * WHEEL_PULSES_PER_CM);
    for (unsigned i = 0; i < 2; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        const uint8_t outer = plan->right ? 8U : 1U;
        enter(plan->first);
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);

        // 中心线尚未重新出现时，单外侧读数应由 PID 纠偏。
        const MissionOutput out = observe(outer, clear - 1U, clear - 1U);
        assert(out.drive == MISSION_TRACK && out.reset_steering);
        assert(plan->right ? target_left > target_right : target_right > target_left);
        assert(observe(outer, 1, 1).drive == MISSION_TRACK);
        assert(!mission.sign_center_seen && !mission.corner_candidate);
        observe(6, 1, 1);
        assert(mission.sign_center_seen);

        enter(plan->first);
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);
        observe(6, clear - 2U, clear - 2U);
        assert(observe(outer, 1, 1).drive == MISSION_TRACK);
        assert(!mission.corner_candidate);
        observe(0, 1, 1);
        observe(0, 1, 1);
        assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());

        // 开放检测后，短暂白缝保留纠偏，回中时应撤销候选。
        observe(outer, 1, 1);
        assert(mission.corner_candidate);
        const float left = target_left, right = target_right;
        for (unsigned tick = 0; tick < 2U; ++tick) {
            assert(observe(0, 1, 1).drive == MISSION_TRACK);
            assert(target_left == left && target_right == right && !MOTION_IsActive());
        }
        assert(observe(plan->right ? 0x04U : 0x02U, 1, 1).drive == MISSION_TRACK);
        assert(mission.state == plan->first + TURN_FIND_CORNER && !mission.corner_candidate);

        observe(outer, 1, 1);
        assert(mission.corner_candidate);
        for (unsigned tick = 1; tick < CORNER_LOST_WHITE_TICKS; ++tick)
            assert(observe(0, 0, 0).drive == MISSION_TRACK && !MOTION_IsActive());
        assert(observe(0, 0, 0).drive == MISSION_WHEELS);
        assert(mission.state == plan->first + TURN_PIVOT && MOTION_IsActive());
        assert(target_left == (plan->right ? 38.0f : 0.0f));
        assert(target_right == (plan->right ? 0.0f : 38.0f));
        finish_corner(plan);
    }
    puts("PASS outer-sensor correction holds across a short white gap; four whites start pivot");
}

static void sign_clear_outer_recovery(void)
{
    const TurnPlan *plan = &turn_plans[0];
    const uint32_t clear = (uint32_t)ceilf(SIGN_CLEAR_CM * WHEEL_PULSES_PER_CM);
    const uint8_t outer_masks[] = {0x01U, 0x08U};
    for (unsigned i = 0; i < sizeof outer_masks / sizeof outer_masks[0]; ++i) {
        enter(plan->first);
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);
        assert(mission.last_mask == 0U);
        assert_speed(observe(0, 0, 0), 38.0f);

        assert(observe(outer_masks[i], clear, clear).drive == MISSION_TRACK);
        const float left = target_left, right = target_right;
        assert(i == 0U ? left < right : left > right);
        for (unsigned tick = 1; tick < LINE_LOST_TICKS; ++tick) {
            assert(observe(0, 1, 1).drive == MISSION_TRACK);
            assert(target_left == left && target_right == right);
            assert(!mission.sign_center_seen && !mission.gliding && !MOTION_IsActive());
        }
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.state == TRK_RIGHT_FIND_CORNER && mission.recovering && MOTION_IsActive());
        assert(target_left == (i == 0U ? 0.0f : MOTION_PIVOT_PPS));
        assert(target_right == (i == 0U ? MOTION_PIVOT_PPS : 0.0f));
        assert(observe(0x06U, 0, 0).reset_steering);
        assert(mission.state == TRK_RIGHT_FIND_CORNER && !mission.recovering && !MOTION_IsActive());
    }
    puts("PASS unarmed right sign: initial white goes straight, outer loss holds steering and starts recovery");
}

static void test_settle(void)
{
    const TurnPlan *plan = &turn_plans[1];
    enter(plan->first);
    see_sign(plan);
    for (unsigned i = 0; i < 9; ++i) observe(15, 0, 0);
    observe(15, 1, 0); // 原应满 200 ms 的这一拍仍有脉冲
    assert(mission.state == TRK_LEFT1_SETTLE);
    assert_off();
    for (unsigned i = 0; i < 8; ++i) observe(15, 0, 0);
    next_periods = 2;
    observe(15, 0, 0); // 漏拍不能证明持续无脉冲
    assert(mission.state == TRK_LEFT1_SETTLE);
    settle(plan);

    enter(plan->first);
    see_sign(plan);
    for (unsigned i = 0; i < SETTLE_TIMEOUT_MS / 20U; ++i) observe(15, 1, 0);
    assert(mission.state == TRK_FAULT);
    assert_off();
    puts("PASS 3 settle resets on pulses and skipped sample; timeout faults");
}

static void test_resume(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        command("MODE,IDLE\nTEST,TASK,1\n");
        read_expected_stage_command(turn_plans[i].first);
        command("MODE,AUTO1\n");
        assert(mission.state == turn_plans[i].first && saved_task_code == 1);
    }
    command("MODE,IDLE\nMODE,AUTO1\n");
    assert(mission.state == TRK_START_TO_DASH && saved_task_code == 0);
    puts("PASS 4 three UART resume entries preserve task code, one-shot selection");
}

static void assert_stop(const char *line)
{
    assert(BT_ApplyDrive(11, 12));
    feed(line);
    // ISR 已刹停且灭灯。模拟同一主循环尚有旧灯光指令时，仍不能重亮。
    assert(BT_StopPending() && left_motor == 0 && right_motor == 0 && !LED_IsBusy());
    assert_off();
    assert(!BT_ApplyDrive(40, 40));
    BT_SetLedPattern(LED_TURN_LEFT);
    BT_ServiceLed();
    assert_off();
    SYS_Task();
    drain();
    assert(SYS_GetMode() == SYS_MODE_ESTOP && mission.state == TRK_INACTIVE && !MOTION_IsActive());
}

static void test_stop(void)
{
    const TurnPlan *right = &turn_plans[0], *left = &turn_plans[1];
    enter(right->first);
    see_sign(right);
    assert_stop("STOP\n");
    enter(right->first);
    see_sign(right);
    settle(right);
    assert_stop("X\r\n");
    enter(left->first);
    see_sign(left);
    settle(left);
    assert_stop("STOP\n");
    enter(right->first);
    see_sign(right);
    settle(right);
    flash_and_clear(right);
    assert_stop("X\n");
    enter(left->first);
    see_sign(left);
    settle(left);
    flash_and_clear(left);
    start_corner(left, false);
    assert(MOTION_IsActive());
    assert_stop("X\n");
    puts("PASS 5 ISR stop during settle, either lamp, clear motion and pivot");
}

static void double_stripe(unsigned distance)
{
    const uint32_t min_gap = (uint32_t)ceilf(DOUBLE_LINE_MIN_GAP_CM * WHEEL_PULSES_PER_CM);
    observe(6, distance, distance);
    observe(15, 1, 1);
    observe(15, 1, 1);
    observe(6, 1, 1);
    observe(6, 1, 1);
    observe(15, min_gap - 2U, min_gap - 2U);
    observe(15, 1, 1);
}

static void ring(bool right, MissionOutput first)
{
    assert(first.drive == MISSION_WHEELS);
    const float radius = right ? ISLAND_RIGHT_RADIUS_CM : ISLAND_LEFT_RADIUS_CM;
    const float half_track = WHEEL_TRACK_CM * 0.5f;
    const float ratio = (radius - half_track) / (radius + half_track);
    const float initial_outer = right ? first.wheels.left : first.wheels.right;
    const float initial_inner = right ? first.wheels.right : first.wheels.left;
    assert(initial_outer == 50.0f);
    assert(fabsf(initial_inner - initial_outer * ratio) < 0.001f);

    const float outer_per_tick = ISLAND_RING_OUTER_PPS * SPEED_SAMPLE_PERIOD_MS / 1000.0f;
    const float inner_per_tick = outer_per_tick * ratio;
    const float ticks_per_deg = 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM /
                                 (outer_per_tick - inner_per_tick);
    const unsigned oblique_tick = (unsigned)ceilf((ISLAND_RING_BLIND_DEG - 10.0f) * ticks_per_deg);
    const unsigned edge_tick = (unsigned)ceilf((ISLAND_RING_BLIND_DEG + 12.0f) * ticks_per_deg);
    const unsigned black_tick = (unsigned)ceilf((ISLAND_RING_BLIND_DEG + 16.0f) * ticks_per_deg);
    const unsigned capture_start = (unsigned)ceilf(360.0f * ticks_per_deg);
    const unsigned capture_tick = capture_start + ISLAND_RING_CAPTURE_TICKS - 1U;
    unsigned prev_outer = 0, prev_inner = 0;

    for (unsigned tick = 1; tick <= capture_tick; ++tick) {
        const unsigned total_outer = (unsigned)(tick * outer_per_tick);
        const unsigned total_inner = (unsigned)(tick * inner_per_tick);
        const unsigned outer = total_outer - prev_outer;
        const unsigned inner = total_inner - prev_inner;
        prev_outer = total_outer;
        prev_inner = total_inner;
        uint8_t mask = 0U;
        if (tick == 50U || tick == oblique_tick || tick >= capture_start) mask = 2U;
        // 过盲区后，外侧探头和全黑都不能提前结束圆环。
        if (tick == edge_tick) mask = 8U;
        if (tick == black_tick) mask = 15U;
        observe(mask, right ? outer : inner, right ? inner : outer);
        if (tick < capture_tick) assert(MOTION_IsActive());
    }
    assert(actual.reset_steering && !MOTION_IsActive());
}

static void run_course(unsigned code, bool narrow)
{
    const unsigned done_before = done_frames, seven_before = final_stage_frames;
    front_seven(code, narrow);
    for (unsigned i = 0; i < 2; ++i) {
        const IslandPlan *plan = &islands[i];
        bool right = i == 0 ? code == 2 : code == 1;
        if (narrow) {
            for (unsigned j = 0; j < (unsigned)plan->min_cm; ++j)
                observe(j % SINGLE_SOLID_RECOVER_TICKS == 0U ? 4 : 0, 1, 1);
        }
        double_stripe(narrow ? 0 : (unsigned)plan->min_cm);
        assert(mission.state == plan->find + ENTER_ISLAND);
        assert_speed(actual, DOUBLE_LINE_PPS);
        ring(right, observe(6, 2, 2));
        assert(mission.state == plan->find + ALIGN_RINGS);
        assert(actual.drive == MISSION_TRACK && actual.cruise_pps == SIGN_CRUISE_PPS);
        assert(target_left + target_right == 2.0f * (SIGN_CRUISE_PPS - 5.0f));
        if (narrow) {
            const float left = target_left, right_target = target_right;
            assert(observe(0, 3, 3).drive == MISSION_TRACK);
            assert(target_left == left && target_right == right_target && !mission.gliding);
            MissionOutput sweep = observe(0, 3, 3);
            assert(sweep.wheels.left < sweep.wheels.right); // 首环在左中探头捕线
            assert(observe(2, 1, 1).reset_steering);
            assert(observe(4, 1, 1).drive == MISSION_TRACK && !MOTION_IsActive());
            assert(observe(7, 1, 1).drive == MISSION_TRACK && !MOTION_IsActive());
            ring(!right, observe(4, 0, 0));
        } else {
            const uint32_t align_pulses = (uint32_t)ceilf(ISLAND_MID_ALIGN_CM * WHEEL_PULSES_PER_CM);
            const MissionOutput before_align = observe(6, align_pulses - 1U, align_pulses - 1U);
            assert(before_align.drive == MISSION_TRACK && before_align.cruise_pps == SIGN_CRUISE_PPS);
            assert(mission.state == plan->find + ALIGN_RINGS && !MOTION_IsActive());
            ring(!right, observe(6, 1, 1));
        }
        assert(mission.state == plan->next);
        assert(actual.drive == MISSION_TRACK && actual.cruise_pps == SIGN_CRUISE_PPS);
    }
    const uint32_t finish_gate = (uint32_t)ceilf(FINISH_MIN_CM * WHEEL_PULSES_PER_CM);
    for (uint32_t i = 0; i < finish_gate; ++i)
        observe(narrow ? (i % 8U == 0U ? 2 : 0) : 6, 1, 1);
    const uint8_t bend_masks[] = {0x0EU, 0x07U};
    for (unsigned i = 0; i < sizeof bend_masks; ++i) {
        for (unsigned tick = 0; tick < ZEBRA_ENTRY_TICKS; ++tick) {
            const MissionOutput out = observe(bend_masks[i], 1, 1);
            assert(out.drive == MISSION_TRACK && out.cruise_pps == SIGN_CRUISE_PPS);
            assert(mission.state == TRK_FIND_FINISH && !MOTION_IsActive());
        }
    }
    assert_speed(observe(0x0FU, 1, 1), SIGN_CRUISE_PPS);
    assert(mission.state == TRK_FIND_FINISH && !MOTION_IsActive());
    assert_speed(observe(0x0FU, 1, 1), FINISH_CROSS_PPS);
    assert(mission.state == TRK_CROSS_FINISH && MOTION_IsActive());
    const uint32_t cross_pulses = (uint32_t)ceilf(FINISH_CROSS_CM * WHEEL_PULSES_PER_CM);
    for (uint32_t i = 0; i + 1U < cross_pulses; ++i) {
        assert_speed(observe(i < 16U && i % 4U < 2U ? 15 : 6, 1, 1), FINISH_CROSS_PPS);
        assert(mission.state == TRK_CROSS_FINISH && MOTION_IsActive());
    }
    assert(observe(6, 1, 1).drive == MISSION_BRAKE);
    assert(mission.state == TRK_FINISH_SETTLE);
    observe(6, 1, 0);
    for (unsigned i = 1; i <= 10; ++i) {
        observe(6, 0, 0);
        if (i < 10) { assert_off(); assert(mission.state == TRK_FINISH_SETTLE); }
    }
    assert(mission.state == TRK_FINISH_FLASH);
    for (unsigned i = 0; i <= 100; ++i) {
        const bool on = i < 100 && i / 25 % 2 == 0;
        assert_lights(on, on);
        observe(6, 0, 0);
    }
    for (unsigned i = 0; i < 15; ++i) observe(6, 0, 0);
    assert(mission.state == TRK_DONE && done_frames == done_before + 1);
    assert(final_stage_frames == seven_before + 1);
}

static void full_course_narrow(unsigned code)
{
    run_course(code, true);
}

static void finish_cross_boundaries(void)
{
    const uint32_t gate = (uint32_t)ceilf(42.0f * WHEEL_PULSES_PER_CM);
    const uint32_t crossing = (uint32_t)ceilf(18.0f * WHEEL_PULSES_PER_CM);
    enter(TRK_FIND_FINISH);
    assert(observe(0x06U, gate - 1U, gate - 1U).cruise_pps == 0.0f);
    for (unsigned tick = 0; tick < ZEBRA_ENTRY_TICKS; ++tick) {
        const MissionOutput out = observe(0x0FU, 0, 0);
        assert(out.drive == MISSION_TRACK && out.cruise_pps == 0.0f);
        assert(mission.state == TRK_FIND_FINISH && !MOTION_IsActive());
    }
    assert(observe(0x06U, 1, 1).cruise_pps == SIGN_CRUISE_PPS);
    assert_speed(observe(0x0FU, 0, 0), SIGN_CRUISE_PPS);
    assert(mission.state == TRK_FIND_FINISH && !MOTION_IsActive());
    assert_speed(observe(0x0FU, 0, 0), FINISH_CROSS_PPS);
    assert(mission.state == TRK_CROSS_FINISH && MOTION_IsActive());
    assert_speed(observe(0x06U, crossing - 1U, crossing - 1U), FINISH_CROSS_PPS);
    assert(mission.state == TRK_CROSS_FINISH && MOTION_IsActive());
    assert(observe(0x06U, 1, 1).drive == MISSION_BRAKE);
    assert(mission.state == TRK_FINISH_SETTLE && !MOTION_IsActive());
    puts("PASS finish: detection gate at 42 cm, brake after 18 cm crossing");
}

static void missed_corner(void)
{
    const uint8_t masks[][4] = {{14, 12, 8, 15}, {7, 3, 1, 15}};
    const uint32_t clear = (uint32_t)ceilf(SIGN_CLEAR_CM * WHEEL_PULSES_PER_CM);
    for (unsigned i = 0; i < sizeof turn_plans / sizeof turn_plans[0]; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        for (unsigned j = 0; j < 4; ++j) {
            enter(plan->first);
            see_sign(plan);
            settle(plan);
            flash_and_clear(plan);
            observe(6, clear, clear);
            observe(masks[plan->right ? 0U : 1U][j], 1, 1);
            for (unsigned tick = 1; tick < CORNER_LOST_WHITE_TICKS; ++tick)
                assert(observe(0, 0, 0).drive == MISSION_TRACK && !MOTION_IsActive());
            assert(observe(0, 0, 0).drive == MISSION_WHEELS);
            assert(mission.state == plan->first + TURN_PIVOT && MOTION_IsActive());
            const float pivot_pps = plan->first == TRK_LEFT2_FIND_SIGN ? 28.0f : 38.0f;
            assert(target_left == (plan->right ? pivot_pps : 0.0f));
            assert(target_right == (plan->right ? 0.0f : pivot_pps));
            finish_corner(plan);
        }
    }
}

static void bar_noise(void)
{
    enter(TRK_ISLAND1_FIND);
    saved_task_code = 1;
    const uint8_t line_masks[] = {0x03U, 0x0CU, 0x06U};
    for (unsigned i = 0; i < sizeof line_masks; ++i) {
        for (unsigned tick = 0; tick < DOUBLE_LINE_TICKS; ++tick)
            assert(observe(line_masks[i], 0, 0).drive == MISSION_TRACK);
        assert(mission.state == TRK_ISLAND1_FIND && mission.bars == SEEK_FIRST);
    }

    enter(TRK_ISLAND1_FIND);
    saved_task_code = 1;
    assert_speed(observe(0x0EU, 0, 0), SIGN_CRUISE_PPS);
    assert_speed(observe(0x0FU, 1, 1), SIGN_CRUISE_PPS);
    assert(mission.bars == LEAVE_FIRST);
    observe(0x06U, 1, 1);
    observe(0x06U, 1, 1);
    assert(mission.bars == SEEK_SECOND);
    assert_speed(observe(0x0EU, 2, 2), SIGN_CRUISE_PPS);
    observe(0x07U, 1, 1);
    assert(mission.state == TRK_ISLAND1_ENTER && MOTION_IsActive());

    enter(TRK_ISLAND1_FIND);
    saved_task_code = 0;
    observe(6, 5, 5);
    observe(15, 1, 1);
    observe(15, 1, 1);
    observe(6, 1, 1);
    observe(6, 1, 1);
    observe(6, 14, 14);
    assert(mission.bars == SEEK_FIRST && mission.state == TRK_ISLAND1_FIND);
    double_stripe(0);
    assert(mission.state == TRK_FAULT);
}

static void island_entry_sync_and_recovery(void)
{
    enter(TRK_ISLAND1_FIND);
    saved_task_code = 1;
    assert_speed(observe(0x0EU, 0, 0), SIGN_CRUISE_PPS);
    const uint32_t first_l = trace.left, first_r = trace.right;
    assert(mission.bar_syncing && mission.bar_sync_l == first_l && mission.bar_sync_r == first_r);

    assert(observe(0x0FU, 0, 2).drive == MISSION_WHEELS);
    assert(target_left == SIGN_CRUISE_PPS + 2.0f * MOTION_SYNC_K);
    assert(target_right == SIGN_CRUISE_PPS - 2.0f * MOTION_SYNC_K);
    assert(mission.bars == LEAVE_FIRST);
    assert(observe(0, 0, 1).drive == MISSION_WHEELS);
    assert(target_left == SIGN_CRUISE_PPS + 3.0f * MOTION_SYNC_K);
    assert(target_right == SIGN_CRUISE_PPS - 3.0f * MOTION_SYNC_K);

    assert(observe(0x06U, 2, 0).drive == MISSION_TRACK && !mission.bar_syncing);
    assert(mission.bars == SEEK_SECOND);
    assert(observe(0x06U, 2, 2).drive == MISSION_TRACK);
    assert_speed(observe(0x0EU, 1, 0), SIGN_CRUISE_PPS);
    assert(mission.bar_syncing && mission.bar_sync_l == trace.left && mission.bar_sync_r == trace.right);
    assert(mission.bar_sync_l != first_l && mission.bar_sync_r != first_r);
    assert(observe(0x0FU, 0, 0).drive == MISSION_WHEELS);
    assert(mission.state == TRK_ISLAND1_ENTER && !mission.bar_syncing);

    enter(TRK_ISLAND1_FIND);
    saved_task_code = 1;
    observe(0x0EU, 1, 1);
    observe(0x0FU, 1, 1);
    assert(mission.bars == LEAVE_FIRST && mission.bar_syncing);
    const uint32_t first_bar_ms = mission.first_bar_ms;
    assert(observe(0x01U, 1, 1).drive == MISSION_TRACK);
    lose_line_to_recover();
    const uint32_t recover_start = ms;
    while (ms - recover_start <= CENTER_WHITE_MAX_MS) {
        assert(observe(0, 0, 0).drive == MISSION_WHEELS);
        assert(MOTION_IsActive() && mission.recovering);
    }
    assert(ms - first_bar_ms > CENTER_WHITE_MAX_MS && mission.bars == SEEK_SECOND);
    assert(observe(0x06U, 0, 1).reset_steering);
    assert(mission.state == TRK_ISLAND1_FIND && !mission.recovering && !MOTION_IsActive());
    assert(mission.bars == SEEK_FIRST && mission.turn_streak == 0U && !mission.bar_syncing);

    double_stripe(0);
    assert(mission.state == TRK_ISLAND1_ENTER && MOTION_IsActive());
    puts("PASS island stripe wheel synchronization and expired stripe reset after recovery");
}

static void double_stripe_min_gap(void)
{
    for (unsigned i = 0; i < sizeof islands / sizeof islands[0]; ++i) {
        const IslandPlan *plan = &islands[i];
        enter(plan->find);
        saved_task_code = 1;
        const uint32_t entry = (uint32_t)ceilf(plan->min_cm * WHEEL_PULSES_PER_CM);
        observe(0x06U, entry, entry);
        observe(0x0FU, 1, 1);
        observe(0x0FU, 1, 1);
        assert(mission.bars == LEAVE_FIRST);
        const float first_cm = mission.first_bar_cm;
        const uint32_t first_ms = mission.first_bar_ms;

        // 码盘每轮 1 脉冲/cm，使用 2.0 和 2.5 cm 覆盖实测约 2.2 cm 的抖动。
        observe(0x06U, 1, 1);
        observe(0x06U, 1, 1);
        assert(mission.bars == SEEK_SECOND);
        assert_speed(observe(0x0FU, i, 0), SIGN_CRUISE_PPS);
        assert_speed(observe(0x0FU, 0, 0), SIGN_CRUISE_PPS);
        assert(mission.state == plan->find && !MOTION_IsActive());
        assert(mission.bars == LEAVE_FIRST && mission.turn_streak == 0U);
        assert(mission.first_bar_cm == first_cm && mission.first_bar_ms == first_ms);

        observe(0x06U, 1U - i, 1);
        observe(0x06U, 0, 0);
        assert(mission.bars == SEEK_SECOND);
        assert_speed(observe(0x0FU, 1, 1), SIGN_CRUISE_PPS); // 正好 4 cm，开始确认第二条。
        assert(mission.bars == SEEK_SECOND && mission.turn_streak == 1U);
        assert(mission.state == plan->find && !MOTION_IsActive());
        assert_speed(observe(0x0FU, 1, 1), DOUBLE_LINE_PPS);
        assert(mission.state == plan->find + ENTER_ISLAND && MOTION_IsActive());
    }
    puts("PASS both island entries reject first-stripe bounce and accept second stripe from 4 cm");
}

static void island2_entry_gaps(void)
{
    const uint32_t gate = (uint32_t)ceilf(ISLAND2_MIN_CM * WHEEL_PULSES_PER_CM);
    enter(TRK_ISLAND2_FIND);
    saved_task_code = 1;
    assert(observe(0x0EU, gate - 1U, gate - 1U).drive == MISSION_TRACK);
    assert(observe(0x0FU, 0, 0).drive == MISSION_TRACK);
    assert(mission.bars == SEEK_FIRST && mission.turn_streak == 0U);
    assert_speed(observe(0x0EU, 1, 1), SIGN_CRUISE_PPS);
    assert(mission.bars == SEEK_FIRST);
    assert_speed(observe(0x0FU, 0, 0), SIGN_CRUISE_PPS);
    assert(mission.bars == LEAVE_FIRST);

    for (unsigned tick = 0; tick < DOUBLE_LINE_TICKS; ++tick) {
        assert_speed(observe(0, 1, 1), SIGN_CRUISE_PPS);
        assert(!mission.gliding);
    }
    assert(mission.bars == SEEK_SECOND);
    observe(0x06U, 1, 1);
    assert_speed(observe(0, 1, 1), SIGN_CRUISE_PPS);
    assert(!mission.gliding && mission.bars == SEEK_SECOND);
    assert_speed(observe(0x0EU, 1, 1), SIGN_CRUISE_PPS);
    assert(observe(0x07U, 1, 1).drive == MISSION_WHEELS);
    assert(mission.state == TRK_ISLAND2_ENTER && MOTION_IsActive());

    const uint8_t off_center[] = {0x01U, 0x04U};
    for (unsigned seeking = 0; seeking < 2U; ++seeking) {
        for (unsigned i = 0; i < sizeof off_center; ++i) {
            enter(TRK_ISLAND2_FIND);
            assert_speed(observe(0x0EU, gate, gate), SIGN_CRUISE_PPS);
            assert_speed(observe(0x0FU, 0, 0), SIGN_CRUISE_PPS);
            if (seeking) {
                for (unsigned tick = 0; tick < DOUBLE_LINE_TICKS; ++tick)
                    observe(0x06U, 0, 0);
            }
            assert(mission.bars == (seeking ? SEEK_SECOND : LEAVE_FIRST));
            assert(observe(off_center[i], 0, 0).drive == MISSION_TRACK);
            const float left = target_left, right = target_right;
            assert(i == 0U ? left < right : left > right);
            const unsigned recover_ticks = i == 0U ? LINE_LOST_TICKS : SINGLE_SOLID_RECOVER_TICKS;
            for (unsigned tick = 1; tick < recover_ticks; ++tick) {
                assert(observe(0, 0, 0).drive == MISSION_TRACK);
                assert(target_left == left && target_right == right && !MOTION_IsActive());
            }
            assert(observe(0, 0, 0).drive == MISSION_WHEELS);
            assert(mission.state == TRK_ISLAND2_FIND && mission.recovering && MOTION_IsActive());
        }
    }
    puts("PASS island 2 entrance gate, centered stripe gaps, and off-center recovery");
}

static void late_resume(void)
{
    const MissionState entries[] = {TRK_ISLAND1_FIND, TRK_ISLAND2_FIND, TRK_FIND_FINISH};
    for (unsigned i = 0; i < 3; ++i) {
        for (int code = 1; code <= 2; ++code) {
            command(code == 1 ? "MODE,IDLE\nTEST,TASK,1\n" : "MODE,IDLE\nTEST,TASK,2\n");
            read_expected_stage_command(entries[i]);
            command("MODE,AUTO1\n");
            assert(mission.state == entries[i] && saved_task_code == code);
            command("MODE,IDLE\nMODE,AUTO1\n");
            assert(mission.state == TRK_START_TO_DASH && saved_task_code == 0);
        }
    }
}

static void late_stops(void)
{
    for (unsigned short_cmd = 0; short_cmd < 2; ++short_cmd) {
        const char *stop = short_cmd ? "X\n" : "STOP\n";
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 2;
        double_stripe(5);
        observe(6, 2, 2);
        assert(mission.state == TRK_ISLAND1_FIRST);
        assert_stop(stop);
        for (MissionState phase = TRK_CROSS_FINISH; phase <= TRK_FINISH_FLASH; ++phase) {
            enter(TRK_FIND_FINISH);
            const uint32_t gate = (uint32_t)ceilf(FINISH_MIN_CM * WHEEL_PULSES_PER_CM);
            observe(6, gate, gate);
            observe(15, 1, 1);
            observe(15, 1, 1);
            if (phase >= TRK_FINISH_SETTLE) {
                const uint32_t cross = (uint32_t)ceilf(FINISH_CROSS_CM * WHEEL_PULSES_PER_CM);
                observe(6, cross, cross);
            }
            if (phase == TRK_FINISH_FLASH)
                for (unsigned i = 0; i < 10; ++i) observe(6, 0, 0);
            assert(mission.state == phase);
            assert_stop(stop);
        }
    }
}

static void ring_capture_boundary(void)
{
    const uint32_t blind = (uint32_t)ceilf(
        ISLAND_RING_BLIND_DEG * 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
    for (int code = 1; code <= 2; ++code) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = code;
        double_stripe(0);
        observe(0x06U, 2, 2);
        assert(mission.state == TRK_ISLAND1_FIRST && MOTION_IsActive());

        const uint32_t inner = 60U, outer = inner + blind - 1U;
        const bool right = code == 2;
        observe(0x06U, right ? outer : inner, right ? inner : outer);
        for (unsigned tick = 1; tick < ISLAND_RING_CAPTURE_TICKS; ++tick)
            observe(0x06U, 0, 0);
        assert(mission.ring_line_streak == ISLAND_RING_CAPTURE_TICKS && MOTION_IsActive());

        const uint8_t tail[] = {0x07U, 0x0FU, 0x0EU, 0x04U, 0x04U, 0x00U};
        for (unsigned i = 0; i < sizeof tail / sizeof tail[0]; ++i) {
            const uint32_t step = i == 0U ? 1U : 0U;
            observe(tail[i], right ? step : 0U, right ? 0U : step);
            assert(mission.state == TRK_ISLAND1_FIRST && MOTION_IsActive());
        }
        assert(mission.ring_line_streak == 0U);

        if (right) {
            // 漏拍使之前的样本失效，当前样本作为下一段连续确认的首拍。
            observe(0x06U, 0, 0);
            observe(0x06U, 0, 0);
            next_periods = 2;
        }
        observe(0x06U, 0, 0);
        assert(mission.ring_line_streak == 1U && MOTION_IsActive());
        for (unsigned tick = 1; tick + 1U < ISLAND_RING_CAPTURE_TICKS; ++tick) {
            observe(0x06U, 0, 0);
            assert(mission.state == TRK_ISLAND1_FIRST && MOTION_IsActive());
        }
        assert(observe(0x06U, 0, 0).reset_steering);
        assert(mission.state == TRK_ISLAND1_ALIGN && MOTION_GetResult() == MOTION_LINE);
        assert(mission.ring_line_streak == 0U);
    }
    puts("PASS ring blind-angle boundary, stripe tail and missed sample filtering, three-sample capture");
}

static void ring_faults(void)
{
    for (unsigned stalled = 0; stalled <= 1; ++stalled) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 2;
        double_stripe(5);
        observe(6, 2, 2);
        for (unsigned i = 1; i <= 220 && MOTION_IsActive(); ++i) {
            // 一组轮子静止；另一组走到角度上限但全程未捕线。
            observe(0, stalled ? 0 : 1, stalled ? 0 : i * 115 / 200 - (i - 1) * 115 / 200);
        }
        assert(mission.state == TRK_FAULT && left_motor == 0 && right_motor == 0);
    }
}

// 理想点探头位于轴前 9 cm。用实际任务轮速积分，编码器仍按整脉冲采样。
static void launch_from_edge(float offset_cm)
{
    float x = offset_cm, heading = 0.0f, left_cm = 0.0f, right_cm = 0.0f;
    unsigned prev_l = 0, prev_r = 0;
    enter_with_mask(TRK_START_TO_DASH, 0);
    for (unsigned tick = 0; tick < 75; ++tick) {
        const float dl = actual.wheels.left * 0.02f / WHEEL_PULSES_PER_CM;
        const float dr = actual.wheels.right * 0.02f / WHEEL_PULSES_PER_CM;
        const float dh = (dl - dr) / WHEEL_TRACK_CM;
        x += (dl + dr) * 0.5f * sinf(heading + dh * 0.5f);
        heading += dh;
        left_cm += dl;
        right_cm += dr;
        unsigned l = (unsigned)(left_cm * WHEEL_PULSES_PER_CM);
        unsigned r = (unsigned)(right_cm * WHEEL_PULSES_PER_CM);
        uint8_t mask = 0U;
        for (unsigned j = 0; j < 4; ++j) {
            float sensor_x = x + 9.0f * sinf(heading) + ((float)j - 1.5f) * 2.5f * cosf(heading);
            if (fabsf(sensor_x) <= 1.85f * 0.5f) mask |= (uint8_t)(1U << j);
        }
        observe(mask, l - prev_l, r - prev_r);
        if (mask != 0U) {
            assert(!mission.launch_seeking && actual.drive == MISSION_TRACK && actual.reset_steering);
            return;
        }
        assert(mission.launch_seeking && mission.state == TRK_START_TO_DASH);
        prev_l = l;
        prev_r = r;
    }
    assert(0 && "launch probe missed the tape");
}

static void launch_and_glide(void)
{
    launch_from_edge(-0.32f);
    launch_from_edge(0.32f);
    enter_with_mask(TRK_CURVE_DASH, 0); // 直接续考也先完成盲起
    assert_speed(actual, LAUNCH_WHITE_PPS);
    observe(0, 2, 2);
    assert(actual.wheels.left == LAUNCH_PROBE_OUTER_PPS && actual.wheels.right == LAUNCH_PROBE_INNER_PPS);
    observe(0, 4, 2);
    assert(actual.wheels.left == LAUNCH_PROBE_INNER_PPS && actual.wheels.right == LAUNCH_PROBE_OUTER_PPS);
    assert(observe(4, 0, 1).drive == MISSION_WHEELS && !mission.launch_seeking);
    assert(target_left == 30.0f * CURVE_SPEED_SCALE && target_right == 24.0f * CURVE_SPEED_SCALE);
    next_periods = 2;
    observe(0, 0, 0);
    assert(!mission.launch_seeking);

    enter_with_mask(TRK_S_CURVE, 0);
    for (unsigned i = 1; i < 15; ++i) observe(0, 1, 1);
    assert(mission.state == TRK_S_CURVE);
    observe(0, 1, 1);
    assert(mission.state == TRK_FAULT && actual.drive == MISSION_BRAKE);
    enter_with_mask(TRK_S_CURVE, 0);
    for (unsigned i = 0; i < 74; ++i) observe(0, 0, 0);
    assert(mission.state == TRK_S_CURVE);
    observe(0, 0, 0);
    assert(mission.state == TRK_FAULT);

    const uint8_t bars[] = {5, 9, 10};
    for (unsigned i = 0; i < sizeof bars; ++i) {
        enter(TRK_S_CURVE);
        observe(bars[i], 0, 0);
        observe(0, 0, 0);
        assert(!was_centered() && actual.drive == MISSION_TRACK && !mission.gliding);
    }
    const MissionState solid_stages[] = {TRK_S_CURVE, TRK_TASK_CODE};
    const uint8_t single_centers[] = {0x02U, 0x04U};
    for (unsigned i = 0; i < sizeof solid_stages / sizeof solid_stages[0]; ++i) {
        for (unsigned side = 0; side < sizeof single_centers; ++side) {
            enter(solid_stages[i]);
            observe(single_centers[side], 0, 0);
            assert(observe(single_centers[side], 0, 0).drive == MISSION_TRACK);
            const float left = target_left, right = target_right;
            const float cruise = solid_stages[i] == TRK_TASK_CODE ? TASK_CRUISE_PPS : 35.0f;
            assert(left == cruise + (side == 0U ? -14.0f : 4.0f));
            assert(right == cruise + (side == 0U ? 4.0f : -14.0f));
            for (unsigned tick = 1; tick < SINGLE_SOLID_RECOVER_TICKS; ++tick) {
                assert(observe(0, 0, 0).drive == MISSION_TRACK && !mission.gliding);
                assert(target_left == left && target_right == right);
                assert(mission.state == solid_stages[i] && !MOTION_IsActive());
            }
            const MissionOutput recovery = observe(0, 0, 0);
            assert(recovery.drive == MISSION_WHEELS && mission.recovering && MOTION_IsActive());
            assert(recovery.wheels.left == (side == 0U ? 0.0f : MOTION_PIVOT_PPS));
            assert(recovery.wheels.right == (side == 0U ? MOTION_PIVOT_PPS : 0.0f));
            assert(observe(0x06U, 0, 0).reset_steering && !MOTION_IsActive());
        }
    }

    enter(TRK_START_TO_DASH);
    observe(0x02U, 0, 0);
    for (unsigned tick = 1; tick < SINGLE_CENTER_WHITE_TICKS; ++tick)
        assert(observe(0, 0, 0).drive == MISSION_TRACK && !mission.gliding);
    assert_speed(observe(0, 0, 0), CENTER_WHITE_PPS);

    enter(TRK_S_CURVE);
    assert_speed(observe(0, 0, 0), CENTER_WHITE_PPS);
    observe(0, 3, 1);
    assert(actual.wheels.left == CENTER_WHITE_PPS - 2 * MOTION_SYNC_K);
    assert(actual.wheels.right == CENTER_WHITE_PPS + 2 * MOTION_SYNC_K);
    assert(observe(0x06U, 0, 0).reset_steering && !mission.gliding);
    assert_speed(observe(0, 0, 0), CENTER_WHITE_PPS);
    observe(0, 29, 30);
    assert(mission.state == TRK_S_CURVE);
    observe(0, 1, 0);
    assert(mission.state == TRK_FAULT);
    enter(TRK_S_CURVE);
    observe(0, 0, 0);
    for (unsigned i = 0; i < 74; ++i) observe(0, 0, 0);
    assert(mission.state == TRK_S_CURVE);
    observe(0, 0, 0);
    assert(mission.state == TRK_FAULT);
    puts("PASS launch, solid single-center recovery, dashed glide, and glide limits");
}

static void recognition_speed_outer_sensor(void)
{
    const struct {
        MissionState state;
        float gate_cm;
    } stages[] = {
        {TRK_TASK_CODE, 0.0f},
        {TRK_RIGHT_FIND_SIGN, RIGHT_SIGN_AFTER_CURVE_CM},
        {TRK_LEFT1_FIND_SIGN, LEFT1_SIGN_AFTER_TURN_CM},
        {TRK_LEFT2_FIND_SIGN, LEFT2_SIGN_AFTER_TURN_CM},
        {TRK_ISLAND1_FIND, ISLAND1_MIN_CM},
        {TRK_ISLAND2_FIND, ISLAND2_MIN_CM},
        {TRK_FIND_FINISH, FINISH_MIN_CM},
    };
    for (unsigned i = 0; i < sizeof stages / sizeof stages[0]; ++i) {
        enter(stages[i].state);
        const uint32_t gate = (uint32_t)ceilf(stages[i].gate_cm * WHEEL_PULSES_PER_CM);
        assert(observe(0x06U, gate, gate).cruise_pps == 25.0f);
        const uint8_t outer_masks[] = {0x01U, 0x08U};
        for (unsigned side = 0; side < sizeof outer_masks / sizeof outer_masks[0]; ++side) {
            observe(outer_masks[side], 0, 0);
            const MissionOutput out = observe(outer_masks[side], 0, 0);
            assert(out.drive == MISSION_TRACK && out.cruise_pps == 25.0f);
            assert(target_left == (side == 0U ? 0.0f : 20.0f));
            assert(target_right == (side == 0U ? 20.0f : 0.0f));
        }
    }
    puts("PASS task, signs, island entries and finish recognition at 25 pps");
}

static void bluetooth_pivot_speed(void)
{
    command("MODE,IDLE\n");
    const char *turns[] = {"TEST,TURN,L,90\n", "TEST,TURN,R,90\n"};
    for (unsigned i = 0; i < sizeof turns / sizeof turns[0]; ++i) {
        command(turns[i]);
        assert(MOTION_IsActive());
        const MotionOutput out = MOTION_Update(sample.left_count, sample.right_count, 0U);
        assert(!out.direct_pwm);
        assert(out.left == (i == 0U ? 0.0f : 28.0f));
        assert(out.right == (i == 0U ? 28.0f : 0.0f));
        MOTION_Abort();
    }
    puts("PASS Bluetooth TEST,TURN retains 28 pps in both directions");
}

static void early_arc_capture_encoder_paths(void)
{
    const struct {
        uint32_t inner, outer;
        MotionResult result;
    } cases[] = {
        {4U, 3U, MOTION_LINE},
        {3U, 0U, MOTION_FAULT},
        {9U, 3U, MOTION_FAULT},
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        enter(TRK_CURVE_DASH);
        observe(0x06U, 12, 12);
        lose_line();
        assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
        assert(target_left > 0.0f && target_left < target_right); // Left arc.

        const MissionOutput out = observe(0x01U, cases[i].inner, cases[i].outer);
        assert(MOTION_GetResult() == cases[i].result && !MOTION_IsActive());
        if (cases[i].result == MOTION_LINE) {
            assert(mission.state == TRK_CURVE_DASH && out.drive == MISSION_WHEELS);
            assert(target_left == 12.0f * CURVE_SPEED_SCALE && target_right == 34.0f * CURVE_SPEED_SCALE && !out.reset_steering);
        } else {
            assert(mission.state == TRK_FAULT && out.drive == MISSION_BRAKE);
            assert(left_motor == 0.0f && right_motor == 0.0f);
        }
    }
    enter(TRK_CURVE_DASH);
    observe(0x06U, 12, 12);
    lose_line();
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
    // Let the entry pulse burst leave the speed window before testing motor PWM.
    for (unsigned i = 0; i < 5U; ++i)
        assert(observe(0, 0, 0).drive == MISSION_WHEELS && MOTION_IsActive());

    const MissionOutput captured = observe(0x08U, 1, 1);
    assert(mission.state == TRK_CURVE_DASH && MOTION_GetResult() == MOTION_LINE);
    assert(captured.drive == MISSION_WHEELS && !captured.reset_steering);
    assert(target_left == 36.0f * CURVE_SPEED_SCALE && target_right == 16.0f * CURVE_SPEED_SCALE && right_motor > 0.0f);
    assert(mission.last_mask == 0x08U);
    const MissionOutput centered = observe(0x06U, 0, 0);
    assert(centered.drive == MISSION_WHEELS && !centered.reset_steering);
    assert(target_left == 28.0f * CURVE_SPEED_SCALE && target_right == 30.0f * CURVE_SPEED_SCALE);
    puts("PASS early arc capture: encoder validation and same-tick curve targets");
}

static void curve_boundaries(void)
{
    enter(TRK_CURVE_DASH);
    observe(0x06U, 12, 12);
    lose_line();
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
    const float normal_inner = target_left;
    assert(target_right == CURVE_DASH_OUTER_PPS && !mission.curve_arc_tightened);

    const float pulses_per_deg = 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM;
    const uint32_t standard_limit = (uint32_t)ceilf(CURVE_DASH_GAP_MAX_DEG * pulses_per_deg);
    const float half_track = WHEEL_TRACK_CM * 0.5f;
    const float recover_ratio = (CURVE_DASH_RECOVER_RADIUS_CM - half_track) /
                                (CURVE_DASH_RECOVER_RADIUS_CM + half_track);
    for (unsigned find_line = 0; find_line < 2U; ++find_line) {
        enter(TRK_CURVE_DASH);
        observe(0x06U, 12, 12);
        lose_line();
        assert(target_left == normal_inner && !mission.curve_arc_tightened);

        observe(0, 1, 1);
        for (uint32_t diff = 1; diff < standard_limit; ++diff) {
            assert(observe(0, 0, 1).drive == MISSION_WHEELS);
            observe(0, 0, 0);
            observe(0, 0, 0);
        }
        const MissionOutput handoff = observe(0, 0, 1);
        assert(handoff.drive == MISSION_WHEELS && mission.state == TRK_CROSS_CURVE_GAP);
        assert(MOTION_IsActive() && mission.curve_arc_tightened);
        assert(handoff.wheels.right == CURVE_DASH_OUTER_PPS);
        assert(fabsf(handoff.wheels.left - recover_ratio * CURVE_DASH_OUTER_PPS) < 0.001f);
        assert(left_motor > 0.0f && right_motor > 0.0f);

        if (find_line) {
            const uint32_t pulses = (uint32_t)ceilf(30.0f * pulses_per_deg);
            assert(observe(0, 3, 3 + pulses).drive == MISSION_WHEELS && MOTION_IsActive());
            assert(observe(0x01U, 0, 0).drive == MISSION_WHEELS);
            assert(target_left == 12.0f * CURVE_SPEED_SCALE && target_right == 34.0f * CURVE_SPEED_SCALE);
            assert(mission.state == TRK_CURVE_DASH && MOTION_GetResult() == MOTION_LINE);
        } else {
            const uint32_t limit = (uint32_t)ceilf(CURVE_DASH_RECOVER_MAX_DEG * pulses_per_deg);
            assert(observe(0, 5, 5 + limit - 1U).drive == MISSION_WHEELS);
            assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
            assert(observe(0, 0, 1).drive == MISSION_BRAKE);
            assert(mission.state == TRK_FAULT && MOTION_GetResult() == MOTION_DONE);
            assert(left_motor == 0.0f && right_motor == 0.0f);
        }
    }

    enter(TRK_CURVE_DASH);
    observe(0x01U, 12, 12);
    assert(trace.line_error == -3.0f);
    lose_line();
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
    assert(target_right == CURVE_DASH_OUTER_PPS && target_left < normal_inner);
    assert(mission.curve_arc_tightened);
    assert(fabsf(target_left - recover_ratio * CURVE_DASH_OUTER_PPS) < 0.001f);

    const uint32_t pulse_diff = (uint32_t)ceilf(
        75.0f * 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM);
    assert(observe(0, 5, 5 + pulse_diff).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
    assert(observe(0x06U, 0, 0).drive == MISSION_WHEELS);
    assert(target_left == 28.0f * CURVE_SPEED_SCALE && target_right == 30.0f * CURVE_SPEED_SCALE);
    assert(mission.state == TRK_CURVE_DASH && MOTION_GetResult() == MOTION_LINE);

    for (unsigned gap = 0; gap <= 1; ++gap) {
        enter(TRK_CURVE_DASH);
        observe(6, 80, 110);
        lose_line();
        assert(mission.state == TRK_CROSS_CURVE_GAP);
        observe(0x07U, 4, 8);
        assert(mission.state == TRK_CURVE_DASH && mission.curve_sign_streak == 1);
        next_periods = gap ? 2U : 1U;
        observe(15, 1, 1);
        if (gap) {
            assert(mission.state == TRK_CURVE_DASH && mission.curve_sign_streak == 1);
            observe(15, 0, 0);
        }
        assert(mission.state == TRK_RIGHT_SETTLE && actual.drive == MISSION_BRAKE);
    }
    enter(TRK_CURVE_DASH);
    assert(actual.drive == MISSION_TRACK);
    assert_speed(observe(0, 1, 1), CENTER_WHITE_PPS);
    observe(0x06U, 11, 11);

    const struct {
        uint8_t mask;
        float left, right;
    } targets[] = {
        {0x01U, 12.0f, 34.0f}, {0x03U, 12.0f, 34.0f},
        {0x02U, 19.0f, 32.0f}, {0x04U, 30.0f, 24.0f},
        {0x08U, 36.0f, 16.0f}, {0x0CU, 36.0f, 16.0f},
        {0x06U, 28.0f, 30.0f},
    };
    for (unsigned i = 0; i < sizeof targets / sizeof targets[0]; ++i) {
        assert(observe(targets[i].mask, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == targets[i].left * 0.85f && target_right == targets[i].right * 0.85f);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == targets[i].left * 0.85f && target_right == targets[i].right * 0.85f);
        assert(mission.state == TRK_CURVE_DASH && !MOTION_IsActive());
    }
    next_periods = 2;
    assert(observe(0, 0, 0).drive == MISSION_WHEELS && mission.last_mask == 0U);
    assert(target_left == 28.0f * CURVE_SPEED_SCALE && target_right == 30.0f * CURVE_SPEED_SCALE);

    enter(TRK_CURVE_DASH);
    observe(0x04U, 12, 12);
    for (unsigned tick = 1; tick < CURVE_INSIDE_WHITE_TICKS; ++tick) {
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == 30.0f * CURVE_SPEED_SCALE && target_right == 24.0f * CURVE_SPEED_SCALE);
        assert(mission.state == TRK_CURVE_DASH && !mission.gliding && !MOTION_IsActive());
    }
    assert(observe(0, 1, 1).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());

    enter(TRK_CURVE_DASH);
    observe(0x02U, 12, 12);
    for (unsigned tick = 1; tick < SINGLE_CENTER_WHITE_TICKS; ++tick) {
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == 19.0f * CURVE_SPEED_SCALE && target_right == 32.0f * CURVE_SPEED_SCALE);
        assert(mission.state == TRK_CURVE_DASH && !MOTION_IsActive());
    }
    assert(observe(0, 1, 1).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
    const MissionOutput captured = observe(0x01U, 0, 0);
    assert(captured.drive == MISSION_WHEELS && !captured.reset_steering);
    assert(target_left == 12.0f * CURVE_SPEED_SCALE && target_right == 34.0f * CURVE_SPEED_SCALE);
    assert(mission.state == TRK_CURVE_DASH && MOTION_GetResult() == MOTION_LINE);

    const uint8_t inside_outer_masks[] = {0x08U, 0x0CU};
    for (unsigned i = 0; i < sizeof inside_outer_masks; ++i) {
        enter(TRK_CURVE_DASH);
        assert(observe(inside_outer_masks[i], 12, 12).drive == MISSION_WHEELS);
        for (unsigned tick = 1; tick < CURVE_INSIDE_OUTER_WHITE_TICKS; ++tick) {
            assert(observe(0, 1, 1).drive == MISSION_WHEELS);
            assert(target_left == 36.0f * CURVE_SPEED_SCALE && target_right == 16.0f * CURVE_SPEED_SCALE);
            assert(mission.state == TRK_CURVE_DASH && !MOTION_IsActive());
        }
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
        assert(!mission.curve_arc_tightened);
        assert(target_left == normal_inner && target_right == CURVE_DASH_OUTER_PPS);
    }

    const uint32_t stop_diff = (uint32_t)ceilf(CURVE_ARC_STOP_DEG * pulses_per_deg);
    const uint32_t sign_inner = (180U - stop_diff) / 2U;
    enter(TRK_CURVE_DASH);
    observe(0x0EU, sign_inner, sign_inner + stop_diff); // 约 90 cm，验证右标计数交接
    assert(mission.state == TRK_RIGHT_FIND_SIGN && mission.turn_streak == 1U);
    assert(observe(15, 1, 1).drive == MISSION_BRAKE && mission.state == TRK_RIGHT_SETTLE);

    for (unsigned black = 0; black <= 1; ++black) {
        enter(TRK_CURVE_DASH);
        observe(6, 90, 90);
        observe(0, 0, stop_diff - 1U);
        observe(0, 0, 0);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(curve_turned_deg(&trace) < CURVE_ARC_STOP_DEG && !mission.arc_stopped);
        assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
        observe(black ? 15 : 0, 0, 1);
        assert(mission.arc_stopped);
        assert(!MOTION_IsActive() && MOTION_GetResult() == MOTION_ABORTED);
        if (!black) {
            assert(mission.state == TRK_CURVE_DASH && actual.drive == MISSION_WHEELS);
            observe(0, 1, 0); // 量化差暂降回门槛以下，也不能重开左弧
            assert(!MOTION_IsActive() && mission.arc_stopped);
            observe(15, 1, 1);
        }
        assert(mission.state == TRK_RIGHT_FIND_SIGN && mission.turn_streak == 1);
        observe(15, 0, 0);
        assert(mission.state == TRK_RIGHT_SETTLE);
    }
    enter(TRK_RIGHT_FIND_SIGN);
    observe(15, 0, 0);
    observe(15, 0, 0);
    assert(mission.state == TRK_RIGHT_FIND_SIGN);
    puts("PASS standard-to-tight arc handoff, capture, search limit, and exit cutoff");
}

static void second_column(void)
{
    first_column();
    observe(15, 1, 1);
    observe(15, 1, 1);
}

static void narrow_task(void)
{
    enter(TRK_TASK_CODE);
    for (unsigned i = 0; i < 12; ++i) assert_speed(observe(0, 1, 1), TASK_CRUISE_PPS);
    assert(observe(2, 0, 0).reset_steering);
    observe(1, 0, 0);
    lose_line_to_recover();
    const uint32_t before_r = mission.mark_r;
    assert(observe(4, 0, 8).reset_steering);
    assert(mission.state == TRK_TASK_CODE && mission.mark_r == before_r + 8);

    unsigned before = task_frames;
    second_column();
    observe(1, 1, 1);
    observe(0, 1, 1);
    assert(mission.task.off_center_exit);
    observe(0, 5, 5);
    assert(mission.state == TRK_TASK_CODE && task_frames == before);
    observe(2, 0, 0);
    assert(mission.state == TRK_CURVE_DASH && task_frames == before + 1);

    before = task_frames;
    second_column();
    observe(0, 1, 1);
    observe(0, 1, 0);
    observe(0, 1, 1);
    observe(0, 0, 1);
    assert(mission.state == TRK_TASK_CODE && task_frames == before);
    observe(15, 0, 0);
    observe(15, 0, 0);
    task_fault(before);

    second_column();
    observe(0, 0, 0);
    for (unsigned i = 0; i < 74; ++i) observe(0, 0, 0);
    assert(mission.state == TRK_TASK_CODE && task_frames == before);
    observe(0, 0, 0);
    task_fault(before);

    second_column();
    observe(0, 16, 16); // 次列离带首拍距首列起点 21 cm
    observe(0, 0, 0);
    observe(0, 4, 4);
    assert(mission.state == TRK_TASK_CODE);
    observe(0, 1, 0);
    task_fault(before);

    second_column();
    observe(0, 1, 1);
    observe(0, 0, 0);
    observe(0, 4, 4);
    assert(mission.state == TRK_TASK_CODE && task_frames == before);
    observe(0, 0, 1);
    assert(mission.state == TRK_CURVE_DASH && task_frames == before + 1);
    puts("PASS task search recovery, dirty exit, third column, 4.5 cm, 25 cm and stalled clearance");
}

static void task_interbar_recovery(void)
{
    const uint8_t outer_masks[] = {0x01U, 0x08U};
    for (unsigned side = 0; side < sizeof outer_masks; ++side) {
        const unsigned before = task_frames;
        first_column();
        assert(observe(outer_masks[side], 1, 1).drive == MISSION_TRACK);
        const float left = target_left, right = target_right;
        assert(side == 0U ? left < right : left > right);
        for (unsigned tick = 1; tick < LINE_LOST_TICKS; ++tick) {
            assert(observe(0, 0, 0).drive == MISSION_TRACK);
            assert(target_left == left && target_right == right && !mission.gliding);
            assert(!MOTION_IsActive());
        }
        const MissionOutput pivot = observe(0, 0, 0);
        assert(pivot.drive == MISSION_WHEELS && mission.recovering && MOTION_IsActive());
        assert(pivot.wheels.left == (side == 0U ? 0.0f : MOTION_PIVOT_PPS));
        assert(pivot.wheels.right == (side == 0U ? MOTION_PIVOT_PPS : 0.0f));
        const uint32_t first_l = mission.task.col1_l, first_r = mission.task.col1_r;
        const uint32_t dl = side == 0U ? 0U : 25U, dr = side == 0U ? 25U : 0U;
        assert(observe(0x06U, dl, dr).reset_steering && !MOTION_IsActive());
        assert(mission.state == TRK_TASK_CODE && mission.task.completed == 1U);
        assert(mission.task.col1_l == first_l + dl && mission.task.col1_r == first_r + dr);
        task_bar(0x07U, 2, 1);
        assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1U);
    }

    enter(TRK_TASK_CODE);
    observe(0x0FU, 1, 1);
    observe(0x0FU, 1, 1);
    for (unsigned tick = 0; tick < LINE_LOST_TICKS; ++tick)
        assert_speed(observe(0, 1, 1), TASK_STRIPE_PPS);
    assert(mission.last_mask == 0x0FU && mission.task.completed == 1U && mission.gliding);
    observe(0x06U, 0, 0);
    for (unsigned tick = 0; tick < LINE_LOST_TICKS; ++tick)
        assert_speed(observe(0, 1, 1), TASK_STRIPE_PPS);
    assert(mission.last_mask == 0x06U && mission.state == TRK_TASK_CODE && !MOTION_IsActive());
    puts("PASS task stripe gaps: centered glide and directional recovery after four whites");
}

static void narrow_handoffs(void)
{
    unsigned before = task_frames;
    enter(TRK_TASK_CODE);
    observe(15, 1, 1);
    observe(15, 1, 1);
    for (unsigned i = 0; i < 8; ++i) {
        unsigned step = i % 2U;
        assert_speed(observe(0, step, step), TASK_STRIPE_PPS);
        assert(mission.state == TRK_TASK_CODE);
    }
    observe(7, 1, 1);
    observe(7, 1, 1);
    observe(0, 1, 1);
    observe(0, 1, 1);
    observe(0, 3, 4);
    assert(mission.state == TRK_CURVE_DASH && task_frames == before + 1);
    assert(distance_from(&trace, mission.mark_l, mission.mark_r) == 4.5f);
    observe(0, 1, 0);
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());

    first_column();
    for (unsigned i = 1; i < CENTER_WHITE_MAX_MS / 20U; ++i)
        assert_speed(observe(0, 0, 0), TASK_STRIPE_PPS);
    assert(observe(0, 0, 0).drive == MISSION_BRAKE && mission.state == TRK_FAULT);

    enter(TRK_ISLAND1_FIND);
    observe(6, 5, 5);
    observe(15, 1, 1);
    observe(15, 1, 1);
    for (unsigned i = 1; i < CENTER_WHITE_MAX_MS / 20U; ++i)
        assert_speed(observe(0, 0, 0), SIGN_CRUISE_PPS);
    assert(observe(0, 0, 0).drive == MISSION_BRAKE && mission.state == TRK_FAULT);
    assert(left_motor == 0 && right_motor == 0);
}

static void stripe_timeouts(void)
{
    first_column();
    uint32_t start = ms;
    while (ms - start + 20U < CENTER_WHITE_MAX_MS) {
        const bool center = (ms - start + 20U) % 1000U == 0U;
        observe(center ? 6U : 0U, 0, 0);
        assert(mission.state == TRK_TASK_CODE);
    }
    assert(observe(0, 0, 0).drive == MISSION_BRAKE);
    assert(ms - start == CENTER_WHITE_MAX_MS && mission.state == TRK_FAULT);
    assert(left_motor == 0 && right_motor == 0);

    enter(TRK_ISLAND1_FIND);
    observe(6, 5, 5);
    observe(15, 1, 1);
    observe(15, 1, 1);
    start = ms;
    for (unsigned i = 0; i <= (unsigned)DOUBLE_LINE_MAX_GAP_CM; ++i)
        observe(15, 1, 1);
    assert(mission.bars == SKIP_STRIPE);
    while (ms - start + 20U < CENTER_WHITE_MAX_MS) {
        assert_speed(observe(15, 0, 0), SIGN_CRUISE_PPS);
        assert(mission.state == TRK_ISLAND1_FIND);
    }
    assert(observe(15, 0, 0).drive == MISSION_BRAKE);
    assert(ms - start == CENTER_WHITE_MAX_MS && mission.state == TRK_FAULT);
    assert(left_motor == 0 && right_motor == 0);
}

static void align_probe_direction(void)
{
    const uint8_t edge_masks[] = {0x01U, 0x08U};
    const uint32_t probe_start = (uint32_t)ceilf(ISLAND_ALIGN_PROBE_CM * WHEEL_PULSES_PER_CM);
    const uint32_t first_sweep = (uint32_t)ceilf(LAUNCH_SWEEP_R_CM * WHEEL_PULSES_PER_CM);
    const uint32_t second_sweep = (uint32_t)ceilf(LAUNCH_SWEEP_L_CM * WHEEL_PULSES_PER_CM);
    const uint32_t recenter = (uint32_t)ceilf(ISLAND_ALIGN_RECENTER_CM * WHEEL_PULSES_PER_CM);

    for (unsigned i = 0; i < sizeof edge_masks / sizeof edge_masks[0]; ++i) {
        enter(TRK_ISLAND2_FIND);
        saved_task_code = 1;
        double_stripe((unsigned)ceilf(ISLAND2_MIN_CM * WHEEL_PULSES_PER_CM));
        ring(true, observe(6, 2, 2));
        assert(mission.state == TRK_ISLAND2_ALIGN && !mission.align_probe_left);

        const bool left_first = i == 0U;
        assert(observe(edge_masks[i], probe_start - 1U, probe_start - 1U).drive == MISSION_TRACK);
        assert(left_first ? trace.line_error < 0.0f : trace.line_error > 0.0f);
        const float initial_left = target_left, initial_right = target_right;
        assert(observe(0, 0, 0).drive == MISSION_TRACK);
        assert(mission.align == ALIGN_TRACK && !mission.gliding);
        assert(target_left == initial_left && target_right == initial_right);
        const float first_left = left_first ? LAUNCH_PROBE_INNER_PPS : LAUNCH_PROBE_OUTER_PPS;
        const float first_right = left_first ? LAUNCH_PROBE_OUTER_PPS : LAUNCH_PROBE_INNER_PPS;
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.align == ALIGN_PROBE && mission.align_probe_left == left_first);
        assert(target_left == first_left && target_right == first_right);
        assert(observe(0, first_sweep - 1U, first_sweep - 1U).drive == MISSION_WHEELS);
        assert(target_left == first_left && target_right == first_right);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == first_right && target_right == first_left);
        assert(observe(0, second_sweep - 1U, second_sweep - 1U).drive == MISSION_WHEELS);
        assert(target_left == first_right && target_right == first_left);
        assert_speed(observe(0, 1, 1), LAUNCH_WHITE_PPS);

        const uint8_t recenter_edge = edge_masks[1U - i];
        const uint8_t recenter_inner = left_first ? 0x04U : 0x02U;
        const MissionOutput caught = observe(recenter_edge, 0, 0);
        assert(caught.drive == MISSION_TRACK && caught.reset_steering);
        assert(mission.align == ALIGN_RECENTER && !MOTION_IsActive());
        const float recenter_left = target_left, recenter_right = target_right;
        assert(left_first ? recenter_left > recenter_right : recenter_left < recenter_right);
        for (unsigned tick = 0; tick < 2U; ++tick) {
            assert(observe(0, 0, 0).drive == MISSION_TRACK);
            assert(mission.align == ALIGN_RECENTER && !mission.gliding);
            assert(target_left == recenter_left && target_right == recenter_right);
        }
        assert(observe(recenter_inner, 1, 1).drive == MISSION_TRACK);
        assert(mission.align == ALIGN_RECENTER && mission.white_ticks == 0U);

        const uint32_t align_started = mission.align_started_ms;
        const float inner_left = target_left, inner_right = target_right;
        for (unsigned tick = 1; tick < LINE_LOST_TICKS; ++tick) {
            assert(observe(0, 0, 0).drive == MISSION_TRACK);
            assert(mission.align == ALIGN_RECENTER && !mission.gliding);
            assert(target_left == inner_left && target_right == inner_right);
        }
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.align == ALIGN_PROBE && mission.align_probe_left != left_first);
        assert(mission.align_ref_l == trace.left && mission.align_ref_r == trace.right);
        assert(mission.align_started_ms == align_started);
        assert(target_left == first_right && target_right == first_left);

        assert(observe(6, 0, 0).reset_steering);
        assert_speed(observe(0, 0, 0), SIGN_CRUISE_PPS);
        assert(mission.align == ALIGN_RECENTER && mission.gliding && !MOTION_IsActive());
        assert(observe(6, recenter - 1U, recenter - 1U).drive == MISSION_TRACK);
        assert(mission.state == TRK_ISLAND2_ALIGN && !MOTION_IsActive());
        assert(observe(6, 1, 1).drive == MISSION_WHEELS);
        assert(mission.state == TRK_ISLAND2_SECOND && MOTION_IsActive());
        assert(!mission.align_probe_left);
    }
    puts("PASS island 2: white gaps hold steering, prolonged loss reprobes, centered glide and recenter allow second ring");
}

static void align_faults(void)
{
    const uint32_t probe_start = (uint32_t)ceilf(ISLAND_ALIGN_PROBE_CM * WHEEL_PULSES_PER_CM);
    const uint32_t distance_limit = (uint32_t)(ISLAND_ALIGN_MAX_CM * WHEEL_PULSES_PER_CM);
    for (unsigned stalled = 0; stalled <= 1; ++stalled) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 1;
        double_stripe(5);
        ring(false, observe(6, 2, 2));
        const uint32_t started = ms;
        assert(observe(0, probe_start, probe_start).drive == MISSION_WHEELS);
        if (stalled) {
            while (ms - started + SPEED_SAMPLE_PERIOD_MS < ISLAND_ALIGN_MAX_MS)
                assert(observe(0, 0, 0).drive == MISSION_WHEELS);
            assert(mission.state == TRK_ISLAND1_ALIGN && !MOTION_IsActive());
            assert(observe(0, 0, 0).drive == MISSION_BRAKE);
            assert(ms - started == ISLAND_ALIGN_MAX_MS);
        } else {
            const uint32_t remaining = distance_limit - probe_start;
            assert_speed(observe(0, remaining, remaining), LAUNCH_WHITE_PPS);
            assert(mission.state == TRK_ISLAND1_ALIGN && !MOTION_IsActive());
            assert(observe(0, 1, 0).drive == MISSION_BRAKE);
        }
        assert(mission.state == TRK_FAULT && actual.drive == MISSION_BRAKE);
        assert(left_motor == 0.0f && right_motor == 0.0f);
    }
    puts("PASS oblique ring capture followed by all white: bounded distance and time");
}

int main(void)
{

    LED_Init();
    PID_Init();
    SYS_Init();
    BT_Init();
    wheel_restart_after_brake();
    enter(TRK_START_TO_DASH);
    observe_raw(0x0FU, 0, 0); // light = {1, 1, 1, 1}
    assert(trace.mask == 0x00U);
    observe_raw(0x0EU, 0, 0); // light = {0, 1, 1, 1}
    assert(trace.mask == 0x01U && trace.line_error < 0.0f);
    observe_raw(0x07U, 0, 0); // light = {1, 1, 1, 0}
    assert(trace.mask == 0x08U && trace.line_error > 0.0f);
    puts("PASS active-low raw sensors: all white, leftmost black, rightmost black");
    run_course(1, false);
    run_course(2, false);
    full_course_narrow(1);
    full_course_narrow(2);
    puts("PASS four complete laps: wide/narrow, both task codes and ring orders");
    finish_cross_boundaries();
    short_outer_white_gaps();
    sharp_s_recovery();
    launch_and_glide();
    recognition_speed_outer_sensor();
    bluetooth_pivot_speed();
    early_arc_capture_encoder_paths();
    curve_boundaries();
    narrow_task();
    task_interbar_recovery();
    narrow_handoffs();
    stripe_timeouts();
    align_probe_direction();
    align_faults();
    task_boundaries();
    task_mask_ratios();
    task_noise_and_width();
    task_windows();
    task_fallbacks();
    task_third_column();
    missed_corner();
    bar_noise();
    double_stripe_min_gap();
    island_entry_sync_and_recovery();
    island2_entry_gaps();
    ring_capture_boundary();
    ring_faults();
    late_resume();
    late_stops();
    stage_cruise_limits();
    skewed_left_sign();
    test_marker_guard();
    test_marker_single_sensor();
    sign_clear_outer_recovery();
    test_settle();
    test_resume();
    test_stop();
    puts("PASS full lap: PID brake writes, corner fallback, both task codes, bars, resume and ISR stops");
    return 0;
}

