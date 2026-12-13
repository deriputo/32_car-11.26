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
static char task_source;
static unsigned done_frames, final_stage_frames, task_frames;
static void drain(void)
{
    while (outgoing) {
        const char done[] = "$ACK,AUTO1,DONE*", stage[] = "$ACK,STG1,7*";
        if (length >= sizeof done - 1 && !memcmp(outgoing, done, sizeof done - 1)) ++done_frames;
        if (length >= sizeof stage - 1 && !memcmp(outgoing, stage, sizeof stage - 1)) ++final_stage_frames;
        const char task[] = "$ACK,TASK,";
        if (length >= sizeof task - 1 && !memcmp(outgoing, task, sizeof task - 1)) {
            ++task_frames;
            task_source = length > sizeof task + 1 ? outgoing[sizeof task + 1] : 0;
        }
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
#include "mission_internal.h"
#include <math.h>
MissionOutput __real_MISSION_UpdateAuto1(const MissionSample *input);
static MissionSample trace;
static MissionOutput actual;
MissionOutput __wrap_MISSION_UpdateAuto1(const MissionSample *input)
{
    trace = *input;
    actual = __real_MISSION_UpdateAuto1(input);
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
#ifdef TRACE_LAP
    const MissionDiag d = MISSION_Diagnostics();
    printf("T %u %u %u %u %u %u %u %u %u %u %u %u %a %a %a %a %a %a %a %u %u\n",
           ms, trace.left, trace.right, trace.mask, d.stage, d.angle_deg, d.capture_ticks,
           d.stop_reason, d.capture_kind, d.recovering, actual.drive, actual.reset_steering,
           actual.wheels.left, actual.wheels.right, actual.cruise_pps, target_left,
           target_right, left_motor, right_motor, actual.limit_turn, MOTION_GetResult());
#endif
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
                ? (uint32_t)ceilf(54.0f * WHEEL_PULSES_PER_CM) : 1U;
            assert(observe(edges[side][0], distance, distance).drive == MISSION_TRACK);
            const float left = target_left, right = target_right;
            for (unsigned tick = 0; tick < 2U; ++tick) {
                const unsigned step = stages[i] == TRK_START_TO_DASH ? 0U : 1U;
                assert(observe(0, step, step).drive == MISSION_TRACK);
                assert(target_left == left && target_right == right && !MOTION_IsActive());
            }
            assert(observe(edges[side][1], 0, 0).drive == MISSION_TRACK);
            assert(mission.state == stages[i] && !mission.recovering && !MOTION_IsActive());
            assert(observe(edges[side][0], 0, 0).drive == MISSION_TRACK);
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
        assert(target_left == (narrow ? 19.0f : 28.0f) * (i == 7 ? CURVE_EXIT_SCALE : CURVE_SPEED_SCALE));
        assert(target_right == (narrow ? 32.0f : 30.0f) * (i == 7 ? CURVE_EXIT_SCALE : CURVE_SPEED_SCALE));
    }
    assert(observe(6, 9, 9).drive == MISSION_WHEELS);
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

static void start_dash_side_pull(void)
{
    const uint8_t edges[] = {0x01U, 0x08U};
    for (unsigned side = 0; side < sizeof edges; ++side) {
        enter(TRK_START_TO_DASH);
        assert(actual.cruise_pps == 25.0f && target_left == 25.0f && target_right == 25.0f);
        assert(observe(6, 54, 54).cruise_pps == 25.0f);
        assert(target_left == 25.0f && target_right == 25.0f);
        assert_speed(observe(0, 0, 0), 25.0f);
        assert(observe(6, 1, 1).cruise_pps == 0.0f);
        assert(target_left == 35.0f && target_right == 35.0f);
        assert_speed(observe(0, 0, 0), 35.0f);
        observe(edges[side], 0, 0);
        for (unsigned tick = 0; tick < 6; ++tick) {
            assert(observe(0, tick != 0U, tick != 0U).drive == MISSION_WHEELS);
            assert(target_left == (side == 0U ? 25.0f : 35.0f));
            assert(target_right == (side == 0U ? 35.0f : 25.0f));
            assert(mission.state == TRK_START_TO_DASH && !mission.recovering && !MOTION_IsActive());
        }
        const MissionOutput caught = observe(6, 1, 1);
        assert(caught.drive == MISSION_TRACK && caught.reset_steering && !mission.gliding);
        assert(target_left == 35.0f && target_right == 35.0f);
        assert_speed(observe(0, 0, 0), 35.0f);
    }
    for (unsigned timeout = 0; timeout < 2; ++timeout) {
        enter(TRK_START_TO_DASH);
        observe(0x01U, 55, 55);
        assert(observe(0, 0, 0).drive == MISSION_WHEELS);
        if (timeout) ms = mission.glide_start_ms + CENTER_WHITE_MAX_MS - 20U;
        else assert(observe(0, 29, 29).drive == MISSION_WHEELS);
        const unsigned step = timeout ? 0U : 1U;
        assert(observe(0, step, step).drive == MISSION_BRAKE);
        assert(mission.state == TRK_FAULT && left_motor == 0.0f && right_motor == 0.0f);
    }
    puts("PASS start dash: 25/35 pps cruise boundary, directional pull from 55 cm, distance and time limits");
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
        assert(mission.state == TRK_LEFT1_FIND_SIGN && mission.sign_history == 0U);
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
    const MissionState defaults[] = {TRK_S_CURVE};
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
        if (plan->right) { assert_speed(observe(6, 1, 1), 28); continue; }
        assert(observe(0x06U, 1, 1).drive == MISSION_TRACK);
        assert(actual.cruise_pps == 28.0f && target_left == 28.0f && target_right == 28.0f);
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
    const uint32_t clear = (uint32_t)ceilf((plan->right ? RIGHT_FALLBACK_CM : SIGN_CLEAR_CM) * WHEEL_PULSES_PER_CM);
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());
    if (narrow_line) {
        assert_speed(observe(0, clear - 3U, clear - 3U), SIGN_CLEAR_PPS);
        assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
        assert(!mission.corner.corner_seen_line);
        next_periods = 2;
        observe(0, 0, 0);
        assert(!mission.corner.corner_seen_line);
        assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
        assert(!mission.corner.corner_seen_line && !MOTION_IsActive());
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

static void task_fast_gap(void)
{
    for (unsigned mode = 0; mode < 4; ++mode) {
        enter(TRK_TASK_CODE);
        for (unsigned i = 0; i < 5; ++i) observe(6, 18, 18);
        const unsigned before = task_frames;
        assert_speed(observe(0, 0, 0), 35);
        MissionOutput sync = observe(0, 2, 1);
        assert(sync.wheels.left < 35 && sync.wheels.right > 35);
        assert_speed(observe(0, 17, 18), 35);
        if (mode == 0) {
            MissionOutput back = observe(2, 0, 0);
            assert(back.drive == MISSION_TRACK && back.reset_steering && back.cruise_pps == 25);
            assert(!mission.task.crossing_gap && !mission.gliding);
            continue;
        }
        for (unsigned cm = 20; cm < 38; ++cm) {
            MissionOutput out = observe(0, 1, 1);
            assert(mission.state == TRK_TASK_CODE && task_frames == before);
            if (cm < 25) assert(out.wheels.left == 16 && out.wheels.right == 28);
            else if (cm < 35) assert(out.wheels.left == 28 && out.wheels.right == 16);
            else assert_speed(out, 25);
        }
        if (mode == 1) {
            task_bar(7, 2, 1);
            task_bar(15, 2, 1);
            assert(saved_task_code == 2 && task_frames == before + 1);
            continue;
        }
        if (mode == 2) ms = mission.glide_start_ms + 2000U - SPEED_SAMPLE_PERIOD_MS;
        unsigned step = mode == 3;
        assert(observe(0, step, step).drive == MISSION_BRAKE && mission.state == TRK_FAULT);
    }
    puts("PASS fast task gap: sync, gate crossing, sweeps, recapture, code and limits");
}

static void task_approach_gap(void)
{
    const uint8_t centers[] = {0x06U, 0x02U, 0x04U};
    assert(TASK_GAP_FALLBACK_MIN_CM == 100.0f && TASK_GAP_FALLBACK_CM == 5.0f);
    for (unsigned i = 0; i < sizeof centers; ++i) {
        enter(TRK_TASK_CODE);
        const unsigned before = task_frames;
        observe(centers[i], 30, 30);
        const unsigned glide_tick = centers[i] == 0x06U ? 1U : SINGLE_CENTER_WHITE_TICKS;
        for (unsigned tick = 1; tick < glide_tick; ++tick)
            assert(observe(0, 0, 0).drive == MISSION_TRACK && !mission.gliding);
        assert_speed(observe(0, 0, 0), 25.0f);
        for (unsigned cm = 1; cm <= 24; ++cm) {
            MissionOutput out = observe(0, 1, 1);
            assert(out.drive == MISSION_WHEELS);
            if (cm < 19) assert_speed(out, 25.0f);
            else if (cm < 22) assert(out.wheels.left == 16 && out.wheels.right == 28);
            else assert(out.wheels.left == 28 && out.wheels.right == 16);
            assert(mission.state == TRK_TASK_CODE && !MOTION_IsActive() && task_frames == before);
        }
        assert(observe(6, 1, 1).reset_steering);
        task_bar(7, 2, 1);
        task_bar(15, 2, 1);
        assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2 && task_frames == before + 1U);
    }
    for (unsigned timeout = 0; timeout < 2; ++timeout) {
        enter(TRK_TASK_CODE);
        observe(6, 30, 30);
        assert_speed(observe(0, 0, 0), 25.0f);
        assert(observe(0, 27, 27).wheels.left == 28.0f);
        assert_speed(observe(0, 1, 1), 25.0f);
        assert_speed(observe(0, 1, 1), 25.0f);
        if (timeout) ms = mission.glide_start_ms + CENTER_WHITE_MAX_MS - SPEED_SAMPLE_PERIOD_MS;
        const unsigned step = timeout ? 0U : 1U;
        assert(observe(0, step, step).drive == MISSION_BRAKE);
        assert(mission.state == TRK_FAULT && left_motor == 0 && right_motor == 0);
    }
    puts("PASS task approach: 19 cm straight, left/right probe, code 2 and both limits");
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
    const uint32_t gap_gate = (uint32_t)ceilf(TASK_GAP_FALLBACK_MIN_CM * WHEEL_PULSES_PER_CM);
    observe(0x06U, gap_gate - gap - 1U, gap_gate - gap - 1U);
    assert_speed(observe(0, 0, 0), TASK_CRUISE_PPS);
    assert_speed(observe(0, gap, gap), TASK_CRUISE_PPS);
    assert(mission.state == TRK_TASK_CODE && task_frames == before + 1U);
    observe(0x06U, 1, 1);
    assert_speed(observe(0, 0, 0), TASK_CRUISE_PPS);
    assert_speed(observe(0, gap - 1U, gap - 1U), TASK_CRUISE_PPS);
    assert(mission.state == TRK_TASK_CODE && !MOTION_IsActive());

    const MissionOutput cross_gap = observe(0, 1, 1);
    assert(cross_gap.drive == MISSION_WHEELS && MOTION_IsActive());
    assert(mission.state == TRK_CROSS_CURVE_GAP && mission.curve.phase == CURVE_NORMAL);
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
    assert(SIGN_CLEAR_CM == 10.0f && SIGN_CLEAR_PPS == 28.0f);
    const uint32_t clear = (uint32_t)ceilf((plan->right ? RIGHT_FALLBACK_CM : SIGN_CLEAR_CM) * WHEEL_PULSES_PER_CM);
    enter(plan->first);
    see_sign(plan);
    settle(plan);
    flash_and_clear(plan);
    // Ignore the second stripe and its tail before 10 cm.
    const uint8_t side = RIGHT_90_MASK_WIDE;
    assert_speed(observe(6, 2, 2), SIGN_CLEAR_PPS);
    assert_speed(observe(0x0FU, 3, 3), 28.0f);
    assert_speed(observe(0x0FU, 0, 0), 28.0f);
    assert(!mission.corner.corner_seen_line && !MOTION_IsActive());
    assert_speed(observe(0x0FU, clear - 6U, clear - 6U), 28.0f);
    assert(!mission.corner.corner_seen_line && !MOTION_IsActive());
    for (unsigned tick = 0; tick < 2U; ++tick) {
        assert_speed(observe(side, 0, 0), 28.0f);
        assert(!mission.corner.corner_seen_line && mission.turn_streak == 0U && !MOTION_IsActive());
    }
    assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
    assert(mission.corner.corner_seen_line && mission.turn_streak == 1U);
    assert(observe(0x06U, 1, 1).reset_steering);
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
    assert_speed(observe(0, 0, 0), SIGN_CLEAR_PPS);
    assert_speed(observe(0, 21, 21), SIGN_CLEAR_PPS);
    assert(observe(0, 10, 10).drive == MISSION_BRAKE);
    assert(mission.state == TRK_FAULT);
    puts("PASS second stripe ignored before 10 cm, white glide distance guard");
    puts("PASS second marker at 5 cm, 19 cm right corner gate and center unlock");
}

static void test_marker_white_until_corner(void)
{
    for (unsigned i = 0; i < sizeof turn_plans / sizeof turn_plans[0]; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        enter(plan->first);
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);

        assert_speed(observe(0, 6, 6), SIGN_CLEAR_PPS);
        for (unsigned cm = 7; cm <= 11; ++cm) {
            assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
            assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());
            assert(!mission.corner.corner_seen_line);
        }
        assert(!mission.corner.corner_seen_line && (plan->right ? mission.gliding : mission.line.white_ticks >= CORNER_LOST_WHITE_TICKS));

        const uint8_t side = plan->right ? RIGHT_90_MASK_WIDE : LEFT_90_MASK_WIDE;
        assert_speed(observe(side, 9, 9), CORNER_90_ADVANCE_PPS);
        assert(mission.corner.corner_seen_line && mission.state == plan->first + TURN_FIND_CORNER);
        assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
        assert(mission.state == plan->first + TURN_ADVANCE && MOTION_IsActive());
    }
    puts("PASS white from 6 to 11 cm holds straight until the real corner");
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
        if (plan->right) {
            assert(out.drive == MISSION_WHEELS && target_right >= 20);
            observe(outer, 10, 10);
        } else assert(out.drive == MISSION_TRACK && out.reset_steering);
        assert(plan->right ? target_left > target_right : target_right > target_left);
        assert(observe(outer, 1, 1).drive == MISSION_TRACK);
        assert(mission.corner.corner_seen_line);
        observe(6, 1, 1);
        assert(mission.corner.corner_seen_line);

        enter(plan->first);
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);
        observe(6, clear - 2U, clear - 2U);
        assert(observe(outer, 1, 1).drive == (plan->right ? MISSION_WHEELS : MISSION_TRACK));
        assert(!mission.corner.corner_seen_line);
        observe(0, 1, 1);
        observe(0, 1, 1);
        assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());

        // 开放检测后，短暂白缝保留纠偏，回中时应撤销候选。
        if (plan->right) observe(6, 8, 8);
        observe(outer, 1, 1);
        assert(mission.corner.corner_seen_line);
        const float left = target_left, right = target_right;
        for (unsigned tick = 0; tick < 2U; ++tick) {
            assert(observe(0, 1, 1).drive == MISSION_TRACK);
            assert(target_left == left && target_right == right && !MOTION_IsActive());
        }
        assert(observe(plan->right ? 0x04U : 0x02U, 1, 1).drive == MISSION_TRACK);
        assert(mission.state == plan->first + TURN_FIND_CORNER && mission.corner.corner_seen_line);

        if (plan->right) observe(outer, 6, 6);
        observe(outer, 1, 1);
        assert(mission.corner.corner_seen_line);
        for (unsigned tick = 1; tick < CORNER_LOST_WHITE_TICKS; ++tick) {
            assert(observe(0, 1, 1).drive == MISSION_TRACK);
            assert(!mission.recovering && !MOTION_IsActive());
        }
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.state == plan->first + TURN_PIVOT && !mission.recovering);
        finish_corner(plan);
    }
    puts("PASS same-side outer sensor: short gap holds steering, sixth white pivots and advances");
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
        assert(mission.line.last_mask == 0U);
        assert_speed(observe(0, 0, 0), SIGN_CLEAR_PPS);

        observe(6, clear - 6, clear - 6);
        for (int k=0; k<4; ++k) {
            observe(outer_masks[i], 0, 0);
            assert(target_left >= 20 && target_right >= 20);
        }
        assert(i ? target_left > target_right : target_left < target_right);
        for (int k=0; k<14; ++k) {
            observe(k==2 ? outer_masks[1-i] : 0, 1, 1);
            assert(!mission.recovering && !MOTION_IsActive() && target_left >= 20 && target_right >= 20);
        }
    }
    puts("PASS unarmed right sign: initial white goes straight, outer loss stays bounded before corner");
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
    observe(6, 0, 0);
    observe(15, min_gap - 1U, min_gap - 1U);
    observe(15, 1, 1);
}

static void ring(bool right, MissionOutput first, uint8_t capture_mask)
{
    assert(first.drive == MISSION_WHEELS);
    const float radius = right ? ISLAND_RIGHT_RADIUS_CM : ISLAND_LEFT_RADIUS_CM;
    const float half_track = WHEEL_TRACK_CM * 0.5f;
    const float ratio = (radius - half_track) / (radius + half_track);
    const float initial_outer = right ? first.wheels.left : first.wheels.right;
    const float initial_inner = right ? first.wheels.right : first.wheels.left;
    assert(radius == 10.0f && initial_outer == 58.0f);
    assert(fabsf(initial_inner - initial_outer * ratio) < 0.001f);

    const float outer_per_tick = ISLAND_RING_OUTER_PPS * SPEED_SAMPLE_PERIOD_MS / 1000.0f;
    const float inner_per_tick = outer_per_tick * ratio;
    const float ticks_per_deg = 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM /
                                 (outer_per_tick - inner_per_tick);
    const unsigned oblique_tick = (unsigned)ceilf((ISLAND_RING_BLIND_DEG - 10.0f) * ticks_per_deg);
    const unsigned edge_tick = (unsigned)ceilf((ISLAND_RING_BLIND_DEG + 12.0f) * ticks_per_deg);
    const unsigned black_tick = (unsigned)ceilf((ISLAND_RING_BLIND_DEG + 16.0f) * ticks_per_deg);
    const unsigned capture_start = (unsigned)ceilf(360.0f * ticks_per_deg);
    const unsigned capture_tick = capture_start + (mission.state == TRK_ISLAND2_FIRST && is_plain_center(capture_mask) ? 2U : ISLAND_RING_CAPTURE_TICKS) - 1U;
    unsigned prev_outer = 0, prev_inner = 0;

    for (unsigned tick = 1; tick <= capture_tick; ++tick) {
        const unsigned total_outer = (unsigned)(tick * outer_per_tick);
        const unsigned total_inner = (unsigned)(tick * inner_per_tick);
        const unsigned outer = total_outer - prev_outer;
        const unsigned inner = total_inner - prev_inner;
        prev_outer = total_outer;
        prev_inner = total_inner;
        uint8_t mask = 0U;
        if (tick == 50U || tick == oblique_tick) mask = 2U;
        if (tick >= capture_start) mask = capture_mask;
        // 过盲区后，外侧探头和全黑都不能提前结束圆环。
        if (tick == edge_tick) mask = 8U;
        if (tick == black_tick) mask = 15U;
        observe(mask, right ? outer : inner, right ? inner : outer);
        if (tick < capture_tick) assert(MOTION_IsActive());
    }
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
        ring(right, observe(6, 2, 2), 0x02U);
        assert(mission.state == plan->find + ALIGN_RINGS);
        observe(6, 1, 1);
        assert(mission.state == plan->find + SECOND_RING && MOTION_IsActive());
        assert(actual.drive == MISSION_WHEELS);
        ring(!right, actual, 0x02U);
        assert(actual.reset_steering && !MOTION_IsActive());
        assert(mission.state == plan->next);
        assert(actual.drive == MISSION_TRACK && actual.cruise_pps == SIGN_CRUISE_PPS);
    }
    const uint32_t finish_gate = (uint32_t)ceilf(FINISH_DETECT_CM * WHEEL_PULSES_PER_CM);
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
    const uint32_t gate = (uint32_t)ceilf(FINISH_DETECT_CM * WHEEL_PULSES_PER_CM);
    const uint32_t crossing = (uint32_t)ceilf(18.0f * WHEEL_PULSES_PER_CM);
    enter(TRK_FIND_FINISH);
    assert(observe(6, 94, 94).cruise_pps == 0.0f);
    assert(observe(6, 1, 1).cruise_pps == SIGN_CRUISE_PPS);
    assert_speed(observe(15, 6, 6), SIGN_CRUISE_PPS);
    assert_speed(observe(15, 0, 0), SIGN_CRUISE_PPS);
    assert(mission.state == TRK_FIND_FINISH);
    observe(6, gate - 102U, gate - 102U);
    for (unsigned tick = 0; tick < ZEBRA_ENTRY_TICKS; ++tick) {
        const MissionOutput out = observe(0x0FU, 0, 0);
        assert_speed(out, SIGN_CRUISE_PPS);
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
    puts("PASS finish: guard at 95 cm and detection at 109 cm, brake after 18 cm crossing");
}

static void missed_corner(void)
{
    const uint8_t masks[][8] = {
        {14, 12, 15, 0x06U, 0x02U, 0x04U, 0x01U, 0x08U},
        {7, 3, 15, 0x06U, 0x02U, 0x04U, 0x01U, 0x08U},
    };
    const uint32_t clear = (uint32_t)ceilf(SIGN_CLEAR_CM * WHEEL_PULSES_PER_CM);
    for (unsigned i = 0; i < sizeof turn_plans / sizeof turn_plans[0]; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        for (unsigned j = 0; j < sizeof masks[0]; ++j) {
            enter(plan->first);
            see_sign(plan);
            settle(plan);
            flash_and_clear(plan);
            const unsigned gate = plan->right ? 25U : clear;
            observe(6, gate, gate);
            const uint8_t last_mask = masks[plan->right ? 0U : 1U][j];
            observe(last_mask, 1, 1);
            assert(mission.corner.corner_seen_line);
            assert(mission.state == plan->first + TURN_FIND_CORNER);
            if (last_mask == (plan->right ? 0x01U : 0x08U)) {
                lose_line_to_recover();
                assert(mission.state == plan->first + TURN_FIND_CORNER);
                assert(target_left == (last_mask == 0x08U ? MOTION_PIVOT_PPS : 0.0f));
                assert(target_right == (last_mask == 0x01U ? MOTION_PIVOT_PPS : 0.0f));
                assert(observe(0x06U, 0, 0).reset_steering);
                assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());
                observe(last_mask, 0, 0);
                assert(observe(0, 0, 0).drive == MISSION_TRACK);
                next_periods = 2U;
                lose_line_to_recover();
                assert(mission.line.last_mask == last_mask && mission.state == plan->first + TURN_FIND_CORNER);
                assert(target_left == (plan->right ? 0.0f : MOTION_PIVOT_PPS));
                assert(target_right == (plan->right ? MOTION_PIVOT_PPS : 0.0f));
                assert(observe(6, 0, 0).reset_steering);
                assert(!mission.recovering && mission.state == plan->first + TURN_FIND_CORNER);
                continue;
            }
            if (plan->right && (last_mask == 15 || last_mask == 2)) {
                for (unsigned tick = 0; tick < 6; ++tick) observe(0, 0, 0);
                assert(mission.state == TRK_RIGHT_FIND_CORNER && !MOTION_IsActive());
                continue;
            }
            assert(CORNER_LOST_WHITE_TICKS == 6U);
            for (unsigned tick = 1; tick < CORNER_LOST_WHITE_TICKS; ++tick) {
                assert(observe(0, 0, 0).drive == MISSION_TRACK && !MOTION_IsActive());
                if (j < 2U)
                    assert(target_left == CORNER_90_ADVANCE_PPS && target_right == CORNER_90_ADVANCE_PPS);
            }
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
    assert(observe(0x01U, 1, 1).drive == MISSION_WHEELS);
    for (unsigned j = 0; j < LINE_LOST_TICKS; ++j)
        assert(observe(0, 0, 0).drive == MISSION_WHEELS);
    assert(mission.recovering && MOTION_IsActive());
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

        // 双轮脉冲平均计程。1.0 cm 处的反复压线仍属于首条。
        observe(0x06U, 1, 1);
        observe(0x06U, 0, 0);
        assert(mission.bars == SEEK_SECOND);
        assert_speed(observe(0x0FU, 0, 0), SIGN_CRUISE_PPS);
        assert_speed(observe(0x0FU, 0, 0), SIGN_CRUISE_PPS);
        assert(mission.state == plan->find && !MOTION_IsActive());
        assert(mission.bars == LEAVE_FIRST && mission.turn_streak == 0U);
        assert(mission.first_bar_cm == first_cm && mission.first_bar_ms == first_ms);

        observe(0x06U, 0, 0);
        observe(0x06U, 0, 0);
        assert(mission.bars == SEEK_SECOND);
        // 分别在 1.5 cm 和 2.5 cm 开始确认第二条。
        assert_speed(observe(0x0FU, 1U + i, i), SIGN_CRUISE_PPS);
        assert(distance_from(&trace, mission.mark_l, mission.mark_r) - first_cm == 1.5f + i);
        assert(mission.bars == SEEK_SECOND && mission.turn_streak == 1U);
        assert(mission.state == plan->find && !MOTION_IsActive());
        assert_speed(observe(0x0FU, 1, 1), DOUBLE_LINE_PPS);
        assert(mission.state == plan->find + ENTER_ISLAND && MOTION_IsActive());
    }
    puts("PASS both island entries reject first-stripe bounce and accept second stripe at 1.5 and 2.5 cm");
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
            assert(observe(off_center[i], 0, 0).drive == (i ? MISSION_TRACK : MISSION_WHEELS));
            const float left = target_left, right = target_right;
            assert(i == 0U ? left == right : left > right);
            const unsigned recover_ticks = i == 0U ? LINE_LOST_TICKS : SINGLE_SOLID_RECOVER_TICKS;
            for (unsigned tick = 1; tick < recover_ticks; ++tick) {
                assert(observe(0, 0, 0).drive == (i ? MISSION_TRACK : MISSION_WHEELS));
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
            const uint32_t gate = (uint32_t)ceilf(FINISH_DETECT_CM * WHEEL_PULSES_PER_CM);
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
        assert(mission.ring.streak == ISLAND_RING_CAPTURE_TICKS && MOTION_IsActive());

        const uint8_t tail[] = {0x07U, 0x0FU, 0x0EU, 0x04U, 0x04U, 0x00U};
        for (unsigned i = 0; i < sizeof tail / sizeof tail[0]; ++i) {
            const uint32_t step = i == 0U ? 1U : 0U;
            observe(tail[i], right ? step : 0U, right ? 0U : step);
            assert(mission.state == TRK_ISLAND1_FIRST && MOTION_IsActive());
        }
        assert(mission.ring.streak == 0U);

        if (right) {
            // 漏拍使之前的样本失效，当前样本作为下一段连续确认的首拍。
            observe(0x06U, 0, 0);
            observe(0x06U, 0, 0);
            next_periods = 2;
        }
        observe(0x06U, 0, 0);
        assert(mission.ring.streak == 1U && MOTION_IsActive());
        for (unsigned tick = 1; tick + 1U < ISLAND_RING_CAPTURE_TICKS; ++tick) {
            observe(0x06U, 0, 0);
            assert(mission.state == TRK_ISLAND1_FIRST && MOTION_IsActive());
        }
        const MissionOutput second = observe(0x06U, 0, 0);
        assert(second.drive == MISSION_WHEELS && !second.wheels.direct_pwm);
        assert(mission.state == TRK_ISLAND1_SECOND && MOTION_IsActive());
        assert((right ? second.wheels.right : second.wheels.left) == ISLAND_RING_OUTER_PPS);
        assert(mission.ring.streak == 1U);
    }
    puts("PASS ring blind-angle boundary, stripe tail and missed sample filtering, three-sample capture");
}

static void sweep_checks(void)
{
    enter(TRK_START_TO_DASH);
    observe(2, 85, 85);
    observe(6, 0, 0);
    observe(0, 0, 0);
    assert(observe(0, 6, 6).wheels.left == 16);
    assert(observe(0, 5, 5).wheels.left == 28);
    assert_speed(observe(0, 10, 10), 25);
    assert(observe(6, 0, 0).reset_steering);
    for (unsigned i = 0; i < 4; ++i) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 2;
        double_stripe(5);
        observe(6, 2, 2);
        observe(i == 0 ? 8 : i == 1 ? 1 : i == 2 ? 15 : 0, 100, 20);
        observe(0, 1, 0);
        observe(6, i >= 2 ? 8 : 2, 0);
        if (i == 1) assert(mission.state == TRK_ISLAND1_FIRST);
        else if (i == 2) assert(mission.state == TRK_FAULT && MISSION_Diagnostics().stop_reason == 2);
        else assert(mission.state == TRK_ISLAND1_SECOND);
    }
    puts("PASS dash sweep, ring edge direction, bar guard and limit capture");
}

static void exit_243(void)
{
    assert(exit_speed_scale(300) == 1);
    assert(fabsf(exit_speed_scale(309)*58 - 53) < 0.01f);
    assert(fabsf(exit_speed_scale(318)*58 - 48) < 0.01f);
    assert(fabsf(exit_speed_scale(350)*58 - 42) < 0.01f);
    enter(TRK_ISLAND2_FIND);
    saved_task_code = 1;
    double_stripe(185);
    observe(6, 2, 2);
    observe(6, 92, 19);
    observe(6, 1, 0);
    assert(mission.state == TRK_ISLAND2_FIRST && MOTION_IsActive());
    observe(0, 16, 0);
    assert(mission.state == TRK_FAULT && MISSION_Diagnostics().stop_reason == 2);
    for (unsigned right=0; right<2; ++right) {
        for (unsigned mode=0; mode<6; ++mode) {
            enter(TRK_ISLAND2_FIND);
            saved_task_code = right ? 1 : 2;
            double_stripe(185);
            observe(6, 2, 2);
            observe(right ? 4 : 2, right ? 95 : 19, right ? 19 : 95);
            assert(mission.ring.phase == RING_CANDIDATE && MOTION_IsActive());
            ms += 20;
            observe(mode == 1 ? 15 : 0, right ? 3 : 0, right ? 0 : 3);
            ms += 20;
            if (mode == 2) ms += 120;
            if (mode == 3) next_periods = 2;
            observe(right ? 1 : 8, right ? 2 : 0, right ? 0 : 2);
            if (mode >= 1 && mode <= 3) {
                assert(mission.ring.phase != RING_SEARCH && MOTION_IsActive());
                continue;
            }
            assert(mission.ring.phase == RING_SEARCH && !MOTION_IsActive());
            assert(right ? target_left < target_right : target_left > target_right);
            if (mode == 4 || mode == 5) {
                if (mode == 4) ms += 400;
                observe(0, mode == 5 ? 6 : 0, mode == 5 ? 6 : 0);
                assert(mission.state == TRK_FAULT);
                continue;
            }
            observe(6, 0, 1);
            assert(mission.state == TRK_ISLAND2_FIRST);
            observe(6, 0, 0);
            assert(mission.state == TRK_ISLAND2_ALIGN);
            observe(6, 1, 1);
            assert(mission.state == TRK_ISLAND2_SECOND);
        }
    }
    puts("PASS V2.4.3 mirrored missed exit, stripe veto, expiry, sample gap, bounded recovery");
}

static void exit_sweep_regression(void)
{
    for (unsigned right = 0; right <= 1; ++right) {
        enter(TRK_ISLAND2_FIND);
        saved_task_code = right ? 1 : 2;
        double_stripe(185);
        observe(6, 2, 2);
        assert(mission.state == TRK_ISLAND2_FIRST);
        observe(right ? 8 : 1, right ? 101 : 20, right ? 20 : 101);
        observe(0, right ? 3 : 0, right ? 0 : 3);
        observe(right ? 4 : 2, right, !right);
        assert(mission.state == TRK_ISLAND2_ALIGN && mission.capture_kind == 3);
        observe(6, 1, 1);
        assert(mission.state == TRK_ISLAND2_SECOND);
    }
    for (unsigned j = 0; j < 3; ++j) {
        const TurnPlan *plan = &turn_plans[j];
        enter(plan->first);
        start_pivot(plan, &trace);
        const unsigned l = plan->right, r = !l;
        MissionOutput out = observe(0, 13*l, 13*r);
        assert(out.wheels.left + out.wheels.right == (j == 2 ? 25 : 26));
        out = observe(0, 4*l, 4*r);
        assert(out.wheels.left + out.wheels.right == (j == 2 ? 20 : 22));
        out = observe(l ? 8 : 1, l, r);
        assert(out.wheels.left + out.wheels.right == (j == 2 ? 18 : 20));
        out = observe(6, l, r);
        assert(out.limit_turn && out.cruise_pps == 24 && mission.state == plan->next);
        for (unsigned k = 0; k < 3; ++k) out = observe(6, 0, 0);
        assert(!out.limit_turn);
    }
    puts("PASS mirrored 344-357-361 island sweep and all three pivot ramps");
}

static void stable_241(void)
{
    enter(TRK_START_TO_DASH);
    observe(4, 85, 85);
    for (unsigned i=0; i<3; ++i) observe(6, 0, 0);
    assert(mission.dash_side == 0);
    observe(0, 0, 0);
    assert_speed(observe(0, 6, 6), 30);
    assert(observe(0, 2, 2).wheels.left == 20);
    assert(observe(6, 1, 1).reset_steering);
    const TurnPlan *plan = &turn_plans[0];
    enter(plan->first);
    see_sign(plan);
    settle(plan);
    flash_and_clear(plan);
    assert_speed(observe(8, 1, 1), 28);
    assert_speed(observe(0, 1, 1), 28);
    assert_speed(observe(5, 1, 1), 28);
    observe(2, 17, 17);
    for (unsigned i=0; i<SINGLE_SOLID_RECOVER_TICKS; ++i) {
        observe(0, 1, 1);
        assert(mission.state == TRK_RIGHT_FIND_CORNER);
    }
    assert(mission.recovering);
    observe(4, 0, 0);
    assert(mission.corner.gate == RIGHT_RELOCK && !mission.recovering);
    observe(8, 1, 1);
    assert(mission.corner.gate != RIGHT_READY);
    for (unsigned i=0; i<3; ++i) observe(6, 0, 0);
    observe(8, 1, 1);
    assert(mission.corner.gate == RIGHT_READY);
    for (unsigned i=0; i<CORNER_LOST_WHITE_TICKS; ++i) observe(0, 0, 0);
    assert(mission.state == TRK_RIGHT_TURN);
    assert(observe(8, 10, 0).wheels.left == 20);
    puts("PASS V2.4.1 clear stale direction, isolated outer launch, early white, relock and right pivot");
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
            if (solid_stages[i] == TRK_TASK_CODE) first_column(); // Between stripes, keep solid-line recovery.
            else enter(solid_stages[i]);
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
    assert_speed(observe(0, 0, 0), START_DASH_CRUISE_PPS);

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
        const float cruise = stages[i].state == TRK_TASK_CODE ? 25.0f : 30.0f;
        const float outer = (cruise - 15.0f) * 2.0f;
        assert(observe(0x06U, gate, gate).cruise_pps == cruise);
        const uint8_t outer_masks[] = {0x01U, 0x08U};
        for (unsigned side = 0; side < sizeof outer_masks / sizeof outer_masks[0]; ++side) {
            observe(outer_masks[side], 0, 0);
            const MissionOutput out = observe(outer_masks[side], 0, 0);
            assert(out.drive == MISSION_TRACK && out.cruise_pps == cruise);
            assert(target_left == (side == 0U ? 0.0f : outer));
            assert(target_right == (side == 0U ? outer : 0.0f));
        }
    }
    puts("PASS task recognition at 25 pps, signs, islands and finish at 30 pps");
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
    assert(mission.line.last_mask == 0x08U);
    const MissionOutput centered = observe(0x06U, 0, 0);
    assert(centered.drive == MISSION_WHEELS && !centered.reset_steering);
    assert(target_left == 28.0f * CURVE_SPEED_SCALE && target_right == 30.0f * CURVE_SPEED_SCALE);
    puts("PASS early arc capture: encoder validation and same-tick curve targets");
}

static void sign_windows(void)
{
    assert(CURVE_DASH_EXIT_SOLID_CM == 10.0f && CURVE_ARC_STOP_DEG == 205.0f);
    for (unsigned i = 0; i < 5; ++i) {
        const TurnPlan *plan = &turn_plans[i < 3 ? i : 0];
        const MissionState start = i < 3 ? plan->first : TRK_CURVE_DASH;
        for (unsigned gap = 1; gap <= 2; ++gap) {
            enter(start);
            if (i < 3) {
                const unsigned gate = (unsigned)ceilf(plan->sign_min_cm * WHEEL_PULSES_PER_CM);
                observe(6, gate, gate);
            } else {
                observe(6, 80, 110);
                lose_line();
                assert(mission.state == TRK_CROSS_CURVE_GAP);
            }
            observe(7, i < 3 ? 0 : 4, i < 3 ? 0 : 8);
            assert(mission.state == start && actual.drive != MISSION_BRAKE);
            const unsigned step = i == 4 ? 10 : 1;
            observe(6, step, step);
            const MissionState waiting = i == 4 ? TRK_RIGHT_FIND_SIGN : start;
            assert(mission.state == waiting && mission.sign_history == 2U);
            if (gap == 2) observe(6, 0, 0);
            observe(14, 0, 0);
            if (gap == 2) {
                assert(mission.state == waiting && actual.drive != MISSION_BRAKE);
            } else {
                assert(mission.state == plan->first + TURN_SETTLE && actual.drive == MISSION_BRAKE);
                assert_off();
                settle(plan);
            }
        }
    }
    puts("PASS sign windows: all three signs, curve capture and exit handoff");
}

// 14:18 出圆内冲的短时右外灯由轮速指令推断，40 ms 遥测没有直接拍到。
// 用 20 ms 合成输入验证控制方向、超时、行程边界和重新捕线。
static void curve_inside_recovery(void)
{
    for (unsigned mode = 0; mode < 5; ++mode) {
        enter(TRK_CURVE_DASH);
        observe(6, 25, 41);
        observe(mode == 1 ? 12 : 8, 0, 0);
        for (unsigned i = 0; i < CURVE_INSIDE_GAP_TICKS; ++i)
            observe(0, i % 2, i % 2);
        assert(mission.curve.phase == CURVE_OPEN && MOTION_IsActive());
        assert(target_left > target_right && target_right > 0);
        if (mode == 0) {
            observe(6, 1, 1);
            assert(mission.state == TRK_CURVE_DASH && mission.curve.phase == CURVE_FOLLOW);
            assert(!MOTION_IsActive());
            lose_line();
            assert(mission.curve.phase == CURVE_NORMAL);
            continue;
        }
        for (unsigned i = 0; i < 8; ++i) {
            observe(0, i % 2, i % 2);
            assert(target_left >= target_right && mission.curve.phase == CURVE_OPEN);
        }
        assert(target_left == target_right);
        observe(0, 1, 1);
        assert(mission.curve.phase == CURVE_WIDE && MOTION_IsActive());
        assert(target_left < target_right && target_left > 0.7f * target_right);
        if (mode == 1) {
            observe(4, 1, 1);
            assert(mission.state == TRK_CURVE_DASH && !MOTION_IsActive());
            continue;
        }
        if (mode == 2) ms += CURVE_INNER_SEARCH_MS;
        if (mode == 3) observe(0, 17, 17);  // 前 5 cm 也计入总限距
        else if (mode == 4) observe(0, 10, 14); // 宽弧到角度上限
        else observe(0, 0, 0);
        assert(mission.state == TRK_FAULT && !MOTION_IsActive());
        assert(left_motor == 0 && right_motor == 0);
    }
    enter(TRK_CURVE_DASH);
    observe(4, 12, 12);
    for (unsigned i=0; i<CURVE_INSIDE_GAP_TICKS; ++i) observe(0, 0, 0);
    assert(mission.curve.phase == CURVE_WIDE);
    observe(0, 10, 14);
    assert(mission.state == TRK_FAULT && !MOTION_IsActive());
    enter(TRK_CURVE_DASH);
    observe(8, 12, 12);
    next_periods = 2;
    lose_line();
    assert(mission.curve.phase == CURVE_NORMAL);
    enter(TRK_CURVE_DASH);
    observe(8, 12, 12);
    for (unsigned i=0; i<CURVE_INSIDE_GAP_TICKS; ++i) observe(0, 0, 0);
    next_periods = 2;
    assert_speed(observe(0, 1, 2), CURVE_OPEN_PPS);
    assert_speed(observe(0, 0, 0), CURVE_OPEN_PPS);
    observe(6, 1, 1);
    assert(mission.state == TRK_CURVE_DASH);
    puts("PASS V2.5 inside drift: correct outward, widen, recapture, expire, limit and reset");
}

static void curve_boundaries(void)
{
    enter(TRK_CURVE_DASH);
    observe(0x06U, 12, 12);
    lose_line();
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
    const float normal_inner = target_left;
    assert(target_right == CURVE_DASH_OUTER_PPS && mission.curve.phase == CURVE_NORMAL);

    const float pulses_per_deg = 0.01745329252f * WHEEL_TRACK_CM * WHEEL_PULSES_PER_CM;
    const uint32_t standard_limit = (uint32_t)ceilf(CURVE_DASH_GAP_MAX_DEG * pulses_per_deg);
    const float half_track = WHEEL_TRACK_CM * 0.5f;
    const float recover_ratio = (CURVE_DASH_RECOVER_RADIUS_CM - half_track) /
                                (CURVE_DASH_RECOVER_RADIUS_CM + half_track);
    for (unsigned find_line = 0; find_line < 2U; ++find_line) {
        enter(TRK_CURVE_DASH);
        observe(0x06U, 12, 12);
        lose_line();
        assert(target_left == normal_inner && mission.curve.phase == CURVE_NORMAL);

        observe(0, 1, 1);
        for (uint32_t diff = 1; diff < standard_limit; ++diff) {
            assert(observe(0, 0, 1).drive == MISSION_WHEELS);
            observe(0, 0, 0);
            observe(0, 0, 0);
        }
        const MissionOutput handoff = observe(0, 0, 1);
        assert(handoff.drive == MISSION_WHEELS && mission.state == TRK_CROSS_CURVE_GAP);
        assert(MOTION_IsActive() && mission.curve.phase == CURVE_TIGHT);
        assert(handoff.wheels.right == CURVE_EXIT_PPS);
        assert(fabsf(handoff.wheels.left - recover_ratio * CURVE_EXIT_PPS) < 0.001f);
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
    assert(target_right == CURVE_EXIT_PPS && target_left < normal_inner);
    assert(mission.curve.phase == CURVE_TIGHT);
    assert(fabsf(target_left - recover_ratio * CURVE_EXIT_PPS) < 0.001f);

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
        assert(mission.state == TRK_CURVE_DASH && mission.sign_history == 1);
        next_periods = gap ? 2U : 1U;
        observe(15, 1, 1);
        if (gap) {
            assert(mission.state == TRK_CURVE_DASH && mission.sign_history == 1);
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
        assert(target_left == targets[i].left * CURVE_SPEED_SCALE && target_right == targets[i].right * CURVE_SPEED_SCALE);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == targets[i].left * CURVE_SPEED_SCALE && target_right == targets[i].right * CURVE_SPEED_SCALE);
        assert(mission.state == TRK_CURVE_DASH && !MOTION_IsActive());
    }
    next_periods = 2;
    assert(observe(0, 0, 0).drive == MISSION_WHEELS && mission.line.last_mask == 0U);
    assert(target_left == 28.0f * CURVE_SPEED_SCALE && target_right == 30.0f * CURVE_SPEED_SCALE);

    enter(TRK_CURVE_DASH);
    observe(0x04U, 12, 12);
    assert(CURVE_INSIDE_GAP_TICKS == 4U && CURVE_GAP_WHITE_TICKS == 2U);
    for (unsigned tick = 1; tick < CURVE_INSIDE_GAP_TICKS; ++tick) {
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == 30.0f * CURVE_SPEED_SCALE && target_right == 24.0f * CURVE_SPEED_SCALE);
        assert(mission.state == TRK_CURVE_DASH && !mission.gliding && !MOTION_IsActive());
    }
    assert(observe(0, 1, 1).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());

    enter(TRK_CURVE_DASH);
    observe(0x02U, 12, 12);
    for (unsigned tick = 1; tick < CURVE_GAP_WHITE_TICKS; ++tick) {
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
        for (unsigned tick = 1; tick < CURVE_INSIDE_GAP_TICKS; ++tick) {
            assert(observe(0, 1, 1).drive == MISSION_WHEELS);
            assert(target_left == 36.0f * CURVE_SPEED_SCALE && target_right == 16.0f * CURVE_SPEED_SCALE);
            assert(mission.state == TRK_CURVE_DASH && !MOTION_IsActive());
        }
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
        assert(mission.curve.phase == CURVE_OPEN);
        assert(target_left > target_right && target_right > 0);
    }

    const uint32_t stop_diff = (uint32_t)ceilf(CURVE_ARC_STOP_DEG * pulses_per_deg);
    const uint32_t sign_inner = (180U - stop_diff) / 2U;
    enter(TRK_CURVE_DASH);
    observe(0x0EU, sign_inner, sign_inner + stop_diff); // 约 90 cm，验证右标计数交接
    assert(mission.state == TRK_CURVE_DASH && mission.sign_history == 0U);
    assert(observe(6, 1, 1).reset_steering && mission.state == TRK_RIGHT_FIND_SIGN);

    enter(TRK_CURVE_DASH);
    observe(6, 62, 96); // 79 cm, 34 pulses of difference (~144.3 degrees)
    assert(observe(6, 10, 10).drive == MISSION_WHEELS);
    assert(mission.state == TRK_CURVE_DASH);
    assert(observe(6, 11, 11).reset_steering && mission.state == TRK_RIGHT_FIND_SIGN);

    for (unsigned side = 0; side < 2; ++side) {
        const uint8_t edge = side ? 8U : 1U;
        for (uint8_t center = 2; center <= 6; center += 2) {
            enter(TRK_CURVE_DASH);
            observe(6, 90, 90);
            observe(0, 0, stop_diff - 1U);
            observe(0, 0, 0);
            assert(mission.state == TRK_CROSS_CURVE_GAP);
            for (unsigned tick = 0; tick < 2; ++tick) {
                assert(observe(edge, 1, tick ? 1 : 2).drive == MISSION_WHEELS);
                assert(mission.state == TRK_CURVE_DASH && MOTION_GetResult() == MOTION_LINE);
                assert(target_left == (side ? 36.0f : 12.0f) * CURVE_EXIT_SCALE);
                assert(target_right == (side ? 16.0f : 34.0f) * CURVE_EXIT_SCALE);
            }
            assert(observe(center, 1, 1).reset_steering && mission.state == TRK_RIGHT_FIND_SIGN);
        }
    }

    for (unsigned black = 0; black <= 1; ++black) {
        enter(TRK_CURVE_DASH);
        observe(6, 90, 90);
        observe(0, 0, stop_diff - 1U);
        observe(0, 0, 0);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(curve_turned_deg(&trace) < CURVE_ARC_STOP_DEG);
        assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
        observe(black ? 15 : 0, 0, 1);
        if (!black) {
            assert(curve_turned_deg(&trace) >= CURVE_ARC_STOP_DEG);
            assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
            assert(actual.drive == MISSION_WHEELS && target_left < target_right);
            observe(0, 1, 1);
            assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
            observe(15, 1, 1);
        }
        assert(!MOTION_IsActive() && MOTION_GetResult() == MOTION_LINE);
        assert(mission.state == TRK_CURVE_DASH && mission.sign_history == 1);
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
    assert(mission.line.last_mask == 0x0FU && mission.task.completed == 1U && mission.gliding);
    observe(0x06U, 0, 0);
    for (unsigned tick = 0; tick < LINE_LOST_TICKS; ++tick)
        assert_speed(observe(0, 1, 1), TASK_STRIPE_PPS);
    assert(mission.line.last_mask == 0x06U && mission.state == TRK_TASK_CODE && !MOTION_IsActive());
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
    const uint32_t recenter = (uint32_t)ceilf(ISLAND_ALIGN_RECENTER_CM * WHEEL_PULSES_PER_CM);

    for (unsigned i = 0; i < sizeof edge_masks / sizeof edge_masks[0]; ++i) {
        enter(TRK_ISLAND2_FIND);
        saved_task_code = 1;
        double_stripe((unsigned)ceilf(ISLAND2_MIN_CM * WHEEL_PULSES_PER_CM));
        ring(true, observe(6, 2, 2), 0x03U);
        assert(mission.state == TRK_ISLAND2_ALIGN && mission.align_probe_left);

        const bool left_first = i == 0U;
        assert(observe(edge_masks[i], probe_start - 1U, probe_start - 1U).drive == MISSION_TRACK);
        assert(left_first ? trace.line_error < 0.0f : trace.line_error > 0.0f);
        const float initial_left = target_left, initial_right = target_right;
        assert(observe(0, 0, 0).drive == MISSION_TRACK);
        assert(mission.align == ALIGN_TRACK && !mission.gliding);
        assert(target_left == initial_left && target_right == initial_right);
        const float first_left = left_first ? ISLAND_ALIGN_INNER_PPS : ISLAND_ALIGN_OUTER_PPS;
        const float first_right = left_first ? ISLAND_ALIGN_OUTER_PPS : ISLAND_ALIGN_INNER_PPS;
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.align == ALIGN_PROBE && mission.align_probe_left == left_first);
        assert(target_left == initial_left && target_right == initial_right);
        // Preserve the V2.5 encoder stimuli. Three straight centimeters
        // no longer reverse the turn. The travel cap still ends the sweep.
        assert(observe(0, 2, 2).drive == MISSION_WHEELS);
        assert(target_left == initial_left && target_right == initial_right);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(mission.align == ALIGN_PROBE && target_left == initial_left && target_right == initial_right);
        assert(observe(0, 5, 5).drive == MISSION_WHEELS);
        assert(mission.align == ALIGN_RETURN && target_left == first_right && target_right == first_left);
        assert(observe(0, 1, 1).drive == MISSION_WHEELS);
        assert(target_left == first_right && target_right == first_left);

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
        assert(mission.align == ALIGN_RECENTER && mission.line.white_ticks == 0U);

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

static void enter_single_center(unsigned island, bool pull_left)
{
    const IslandPlan *plan = &islands[island];
    enter(plan->find);
    // A right-hand first arc needs a left correction, and vice versa.
    saved_task_code = pull_left != plan->reverse_order ? 2 : 1;
    double_stripe((unsigned)plan->min_cm);
    ring(pull_left, observe(6, 2, 2), pull_left ? 2U : 4U);
    assert(mission.state == plan->find + ALIGN_RINGS && mission.align == ALIGN_SHORT);
    assert(mission.align_probe_left == pull_left && !MOTION_IsActive());
}

static void align_after_arc(void)
{
    // Synthetic 20 ms counts. The 14:35 telemetry only samples every other tick.
    // Inner hit, one outer hit at 80 ms, then white. The previous outer wheel
    // coasts ahead by three pulses before the correction starts taking effect.
    static const uint8_t pulses[][2] = {
        {0,1}, {1,1}, {0,1}, {0,1}, {1,1}, {1,0}, {0,1}, {1,0}, {0,0},
        {1,0}, {1,0}, {0,0}, {1,0}, {0,0}, {1,0}, {1,0}, {0,0}, {1,0}, {0,0}
    };
    for (unsigned island = 0; island < 2; ++island) {
        for (unsigned left = 0; left < 2; ++left) {
            enter_single_center(island, left);
            const uint32_t start = ms;
            for (unsigned j = 0; j < sizeof pulses / sizeof pulses[0]; ++j) {
                const uint8_t edge = left ? 1 : 8;
                observe(j == 3 ? edge : 0, pulses[j][left], pulses[j][!left]);
                assert(mission.state == islands[island].find + ALIGN_RINGS);
                assert(left ? target_left < target_right : target_left > target_right);
                if (j >= 4) assert(mission.align == ALIGN_PROBE);
                if (j >= 3 && j < 15) assert((left ? target_left : target_right) == 0);
                if (j >= 15) assert((left ? target_left : target_right) == ISLAND_ALIGN_INNER_PPS);
            }
            assert(ms - start == 380);
            // A real center hit has priority over the turn threshold. The two
            // following centimeters are still checked before starting arc two.
            assert(observe(left ? 2 : 4, !left, left).reset_steering);
            assert(mission.align == ALIGN_RECENTER && !MOTION_IsActive());
            assert(observe(6, 1, 1).drive == MISSION_TRACK);
            assert(observe(6, 1, 1).drive == MISSION_WHEELS);
            assert(mission.state == islands[island].find + SECOND_RING && MOTION_IsActive());
            assert(mission.ring.right != (bool)left);
        }
    }
    puts("PASS V2.5.1: arc carry-over, single outer hit, delayed recapture, both islands and both directions");
}

static void align_stopped_run(void)
{
    // 14:35 板上保留的首圈捕线和开始搜线计数分别为 (800,959)、(804,965)。
    // 中间各 20 ms 拍是与 40 ms 遥测和这两个计数点相容的一组模拟输入。
    static const uint8_t steps[][3] = {
        // mask, dl, dr
        {4,0,1}, {0,0,1}, {0,1,1}, {8,0,1}, {8,1,1}, {0,0,0}, {0,1,1},
        {0,1,0}, {0,0,0}, {0,1,0}, {0,1,0}, {0,0,0}, {0,1,1}, {0,0,0},
        {0,1,0}, {0,0,0}, {0,0,1}, {0,1,0}, {0,0,0}, {0,1,1}, {0,0,0},
        {0,0,0}, {0,1,1}, {0,0,0}, {0,1,0}, {0,0,1}, {0,0,0}, {0,1,1}
    };
    enter_single_center(0, false);
    for (unsigned i = 0; i < sizeof steps / sizeof steps[0]; ++i) {
        observe(steps[i][0], steps[i][1], steps[i][2]);
        const uint32_t elapsed = ms - mission.align_started_ms;
        assert(mission.state == TRK_ISLAND1_ALIGN);
        if (elapsed == 180) {
            assert(mission.align == ALIGN_PROBE);
            assert(mission.align_ref_l - mission.mark_l == 4 && mission.align_ref_r - mission.mark_r == 6);
        }
        if (elapsed >= 180 && elapsed < 340) assert(target_left == 30 && target_right == 0);
        if (elapsed >= 340 && elapsed < 560) assert(target_left > target_right && target_right > 0);
    }
    assert(mission.align == ALIGN_RETURN && target_left < target_right);
    observe(0, 1, 2);
    assert(target_left < target_right);
    assert(observe(0, 2, 8).drive == MISSION_BRAKE && MISSION_Diagnostics().stop_reason == 5);
    puts("PASS V2.5.1: 14:35 captured encoder offsets, hold through 360 ms and stop on persistent white");
}

static void align_sweep_limits(void)
{
    for (unsigned left = 0; left < 2; ++left) {
        const unsigned l = !left, r = left;
        for (unsigned straight = 0; straight < 2; ++straight) {
            enter_single_center(0, left);
            // First reach the search window, then add three pulses of residual
            // motion. Five pulses of correction only give two net pulses.
            observe(left ? 1 : 8, 1, 1);
            observe(0, 2, 2);
            assert(mission.align == ALIGN_PROBE);
            if (straight) {
                observe(0, 6, 6);
                assert(mission.align == ALIGN_PROBE);
                observe(0, 1, 1);
            } else {
                observe(0, 3 * r, 3 * l);
                observe(0, 5 * l, 5 * r);
                assert(mission.align == ALIGN_PROBE && (left ? target_left : target_right) == 0);
                observe(0, 3 * l, 3 * r);
            }
            assert(mission.align == ALIGN_RETURN && (left ? target_left > target_right : target_left < target_right));
            // The first part of the return may still be moving the wrong way.
            const unsigned coast = straight ? 0 : 2;
            observe(0, coast * l, coast * r);
            if (straight) observe(0, 9, 9);
            else observe(0, 8 * r, 8 * l);
            assert(mission.align == ALIGN_RETURN && mission.state == TRK_ISLAND1_ALIGN);
            assert(target_left != target_right);
            assert(observe(0, straight || left, straight || !left).drive == MISSION_BRAKE);
            const MissionDiag d = MISSION_Diagnostics();
            assert(mission.state == TRK_FAULT && d.stage == TRK_ISLAND1_ALIGN && d.stop_reason == 5);
        }
    }
    puts("PASS V2.5.1: signed net progress and bounded return by travel or wheel difference, no blind straight");
}

static void align_repeated_gaps(void)
{
    enter_single_center(0, false);
    observe(8, 1, 1);
    observe(0, 2, 2);
    const uint32_t last_edge = ms - SPEED_SAMPLE_PERIOD_MS;
    while (ms - last_edge + SPEED_SAMPLE_PERIOD_MS < ISLAND_ALIGN_PULL_MS) {
        observe(0, 0, 0);
        assert(target_left == SIGN_CRUISE_PPS && target_right == 0);
    }
    observe(0, 0, 0);
    assert(ms - last_edge == ISLAND_ALIGN_PULL_MS && target_right == ISLAND_ALIGN_INNER_PPS);
    // Reacquire and lose the same edge after already spending the original turn.
    assert(observe(8, 5, 0).reset_steering);
    for (unsigned i = 0; i < LINE_LOST_TICKS; ++i) observe(0, 0, 0);
    assert(mission.align == ALIGN_PROBE && target_left > target_right);
    observe(0, 1, 0);
    assert(mission.align == ALIGN_PROBE && target_left > target_right);
    observe(0, 1, 0);
    assert(mission.align == ALIGN_RETURN && target_left < target_right);
    // A centered gap may coast briefly but cannot stay in glide indefinitely.
    assert(observe(6, 0, 0).reset_steering);
    for (unsigned i = 1; i < LINE_LOST_TICKS; ++i) assert_speed(observe(0, 0, 0), SIGN_CRUISE_PPS);
    observe(0, 0, 0);
    assert(!mission.gliding && mission.align == ALIGN_PROBE && target_left > target_right);
    assert(observe(1, 0, 0).reset_steering);
    for (unsigned i = 0; i < LINE_LOST_TICKS; ++i) observe(0, 0, 0);
    assert(mission.align == ALIGN_PROBE && target_left == 0 && target_right == SIGN_CRUISE_PPS);
    puts("PASS V2.5.1: pull expiry, repeated losses, centered gap limit and fresh opposite edge");
}

static void align_faults(void)
{
    const uint32_t probe_start = (uint32_t)ceilf(ISLAND_ALIGN_PROBE_CM * WHEEL_PULSES_PER_CM);
    const uint32_t distance_limit = (uint32_t)(ISLAND_ALIGN_MAX_CM * WHEEL_PULSES_PER_CM);
    for (unsigned stalled = 0; stalled <= 1; ++stalled) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 1;
        double_stripe(5);
        ring(false, observe(6, 2, 2), 0x03U);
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
            assert(observe(0, remaining, remaining).drive == MISSION_WHEELS);
            assert(mission.align == ALIGN_RETURN && target_left != target_right);
            assert(mission.state == TRK_ISLAND1_ALIGN && !MOTION_IsActive());
            assert(observe(0, 1, 0).drive == MISSION_BRAKE);
        }
        assert(mission.state == TRK_FAULT && actual.drive == MISSION_BRAKE);
        assert(left_motor == 0.0f && right_motor == 0.0f);
    }
    puts("PASS oblique ring capture followed by all white: bounded distance and time");
}

// 14:58:45 先压左外灯，紧弧扫到短暂的右中灯，随后全白。
static void cross_inside_gap(void)
{
    enter(TRK_CURVE_DASH);
    observe(1, 86, 102);
    lose_line();
    assert(mission.curve.phase == CURVE_TIGHT);
    observe(4, 3, 8);
    assert(mission.curve.crossed_inside && !MOTION_IsActive());
    for (unsigned i = 0; i < CURVE_INSIDE_GAP_TICKS; ++i) observe(0, i % 2, i % 2);
    assert(mission.curve.phase == CURVE_OPEN && target_left > target_right);
}

static void curve_inward_momentum(void)
{
    cross_inside_gap();
    const uint32_t start = mission.curve.search_ms;
    observe(0, 5, 6);
    assert(mission.curve.phase == CURVE_OPEN && target_left > target_right);
    observe(0, 1, 0);  // 刚抵消余转，尚未向外
    assert(mission.curve.phase == CURVE_OPEN && target_left >= target_right);
    observe(0, 1, 0);
    assert(mission.curve.phase == CURVE_WIDE && mission.curve.search_ms == start);
    observe(6, 1, 1);
    assert(mission.state == TRK_CURVE_DASH && !mission.curve.crossed_inside);

    cross_inside_gap();
    observe(0, 3, 1);  // 两脉冲已卸掉差速，仍守住最短直行距离
    assert_speed(actual, CURVE_OPEN_PPS);
    assert(mission.curve.phase == CURVE_OPEN);
    observe(0, 3, 3);
    assert(mission.curve.phase == CURVE_WIDE);

    cross_inside_gap();
    for (unsigned i = 0; i < 45; ++i) {
        observe(0, i % 2 == 0 && i < 42, i % 2 == 0 && i < 42);
        assert(mission.curve.phase == CURVE_OPEN && target_left >= target_right);
        if (ms - mission.curve.search_ms >= CURVE_BIAS_MS) assert_speed(actual, CURVE_OPEN_PPS);
    }
    assert(observe(0, 1, 1).drive == MISSION_BRAKE && !MOTION_IsActive());

    enter(TRK_CURVE_DASH);
    observe(1, 86, 102);
    lose_line();
    observe(4, 1, 2); // 单脉冲量化不能证明紧弧内切
    for (unsigned i = 0; i < CURVE_INSIDE_GAP_TICKS; ++i) observe(0, 0, 0);
    assert(mission.curve.phase == CURVE_WIDE);
    puts("PASS V2.5.2: tight sweep, signed recovery, pulse noise and uninterrupted search budget");
}

static void curve_exit_gate(void)
{
    enter(TRK_CURVE_DASH);
    observe(0, 147, 185); // 15:00:08 约 166 cm、161 度的早亮
    observe(8, 0, 0);
    observe(8, 0, 1);
    assert(mission.state == TRK_CURVE_DASH && mission.curve.phase == CURVE_FOLLOW);
    enter(TRK_CURVE_DASH);
    observe(0, 130, 172);
    observe(8, 0, 0);
    assert(mission.state == TRK_CURVE_DASH && mission.curve.phase == CURVE_FOLLOW);
    enter(TRK_CURVE_DASH);
    observe(0, 159, 201);
    observe(4, 0, 0); // 178 度时单中灯证据不足
    assert(mission.state == TRK_CURVE_DASH && mission.curve.phase == CURVE_FOLLOW);
    observe(4, 0, 1);
    assert(mission.curve.phase == CURVE_EXIT && !MOTION_IsActive());

    enter(TRK_CURVE_DASH);
    observe(0, 150, 188);
    observe(0, 0, 0);
    assert(mission.curve.phase == CURVE_NORMAL);
    observe(8, 4, 8);
    assert(MOTION_GetResult() == MOTION_LINE && mission.curve.phase == CURVE_EXIT);
    assert(mission.state == TRK_CURVE_DASH && target_left > target_right);
    enter(TRK_CURVE_DASH);
    observe(0, 150, 188);
    observe(0, 0, 0);
    observe(8, 0, 5); // 外轮孤转时不能绕过底层编码器校验
    assert(mission.state == TRK_FAULT && !MOTION_IsActive());
    puts("PASS V2.5.2: travel, angle and sensor gates, validated capture before exit");
}

static void begin_exit_test(void)
{
    enter(TRK_CURVE_DASH);
    observe(0, 159, 201);
    observe(8, 0, 0);
    assert(mission.state == TRK_CURVE_DASH && mission.curve.phase == CURVE_EXIT);
    assert(target_left > target_right && !MOTION_IsActive());
}

static void curve_exit_feedback(void)
{
    begin_exit_test();
    const float initial = target_left - target_right;
    const uint32_t started = mission.curve.search_ms;
    observe(0, 0, 1); // 紧弧余转
    observe(0, 2, 1);
    assert(fabsf(target_left - target_right - initial) < 0.01f);
    observe(0, 3, 1);
    assert(target_left > target_right && target_left - target_right < initial);
    observe(0, 3, 1); // 回到约 161 度
    assert_speed(actual, CURVE_EXIT_ALIGN_PPS);
    observe(12, 1, 1);
    assert_speed(actual, CURVE_EXIT_ALIGN_PPS);
    assert(mission.curve.search_ms == started && mission.sign_history == 0);
    observe(6, 0, 0);
    for (unsigned i = 0; i < 40; ++i) {
        observe(0, i % 2, i % 2);
        assert_speed(actual, CURVE_EXIT_ALIGN_PPS);
        assert(mission.curve.phase == CURVE_EXIT && !MOTION_IsActive());
        assert_off();
    }
    observe(14, 0, 0);
    assert(mission.state == TRK_CURVE_DASH && mission.sign_history == 1);
    observe(6, 0, 0);
    observe(15, 0, 0);
    assert(mission.state == TRK_RIGHT_SETTLE && actual.drive == MISSION_BRAKE);
    assert_off();

    begin_exit_test();
    observe(1, 1, 1);
    assert(target_left < target_right);
    assert_speed(observe(0, 0, 0), CURVE_EXIT_ALIGN_PPS);
    observe(14, 0, 0);
    next_periods = 2;
    observe(14, 0, 0);
    assert(mission.sign_history == 1 && mission.curve.phase == CURVE_EXIT);
    observe(14, 0, 0);
    assert(mission.state == TRK_RIGHT_SETTLE);

    begin_exit_test();
    next_periods = 2;
    assert_speed(observe(0, 1, 1), CURVE_EXIT_ALIGN_PPS);
    assert(mission.curve.phase == CURVE_EXIT);
    puts("PASS V2.5.2: taper through white, no arc restart, real sign debounce and missed ticks");
}

static void curve_exit_limits(void)
{
    begin_exit_test();
    observe(0, 1, 1);
    ms = mission.curve.search_ms + CURVE_EXIT_TRIM_MS - SPEED_SAMPLE_PERIOD_MS;
    assert_speed(observe(0, 0, 0), CURVE_EXIT_ALIGN_PPS);
    ms = mission.glide_start_ms + CURVE_INNER_SEARCH_MS - SPEED_SAMPLE_PERIOD_MS;
    assert(observe(0, 0, 0).drive == MISSION_BRAKE);
    begin_exit_test();
    observe(0, 0, 0);
    assert(observe(0, 22, 22).drive == MISSION_BRAKE);
    begin_exit_test();
    observe(6, 10, 10);
    observe(12, 10, 10);
    observe(6, 19, 19);
    assert(observe(8, 1, 1).drive == MISSION_BRAKE);
    begin_exit_test();
    ms = mission.curve.search_ms + CURVE_EXIT_MAX_MS - SPEED_SAMPLE_PERIOD_MS;
    assert(observe(8, 1, 1).drive == MISSION_BRAKE);
    begin_exit_test();
    assert(observe(0, 6, 0).drive == MISSION_BRAKE);
    assert_off();

    ms = UINT32_MAX - 50U;
    sample.left_count = UINT32_MAX - 160U;
    sample.right_count = UINT32_MAX - 202U;
    begin_exit_test();
    observe(0, 3, 2);
    assert(mission.curve.phase == CURVE_EXIT && target_left > target_right);
    observe(14, 1, 1);
    observe(15, 1, 1);
    assert(mission.state == TRK_RIGHT_SETTLE);
    puts("PASS V2.5.2: white and total caps, dead wheel, clock and counter rollover");
}

static void link_boost_test(void)
{
    const unsigned bounds[][2] = {{55,95},{135,170},{65,85}};
    for (unsigned j = 0; j < 3; ++j) {
        const unsigned peak = j == 2 ? 3 : 5;
        const unsigned start = bounds[j][0], end = bounds[j][1];
        enter(j == 2 ? TRK_FIND_FINISH : TRK_ISLAND2_FIND);
        observe(6, start-1, start-1);
        for (int i=0; i<8; ++i) assert(observe(6,0,0).boost_pps == 0);
        for (unsigned i=1; i<=3+peak; ++i) {
            observe(6, i==1, i==1);
            const float expected = i<=3 ? 35 : 35+i-3;
            assert(target_left == expected && target_right == expected);
        }
        observe(4,1,1);
        assert(target_left + target_right == 60 + 2.0f*peak && target_left > target_right);
        const float l = target_left, r = target_right;
        observe(0,0,0);
        assert(target_left == l-peak && target_right == r-peak);
        observe(0,0,0);
        assert(target_left == l-peak && target_right == r-peak);
        for (unsigned i=0; i<8; ++i) observe(6,0,0);
        assert(target_left == 35.0f+peak && target_right == 35.0f+peak);
        next_periods = 2;
        assert(observe(6,0,0).boost_pps == 0 && target_left == 35);
        for (unsigned i=0; i<8; ++i) observe(6,0,0);
        assert(observe(8,0,0).boost_pps == 0);
        for (unsigned i=0; i<8; ++i) observe(6,0,0);
        assert(observe(15,0,0).boost_pps == 0 && target_left == 35);
        for (unsigned i=0; i<8; ++i) observe(6,0,0);
        observe(6,end-start-5,end-start-5);
        assert(target_left == 35.0f+peak);
        for (int i=3; i>=0; --i) {
            observe(6,1,1);
            assert(target_left == 35 + 0.25f*peak*i && target_right == target_left);
        }
    }
    enter(TRK_FIND_FINISH);
    observe(6,90,90);
    for (int i=0; i<8; ++i) assert(observe(6,0,0).boost_pps == 0 && target_left == 35);
    puts("PASS V2.6F link windows, ramp, steering, white hold, edge, bar, missed tick and finish isolation");
}

static void island_return_test(void)
{
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 2;
        double_stripe(0);
        observe(6, 2, 2);
        observe(6, 95, 19);
        observe(6, 1, 0);
        observe(6, 1, 0);
        assert(mission.state == TRK_ISLAND1_SECOND && mission.angle == 0);
        observe(1, 15, 88);  // 310 degrees, outer left
        for (unsigned tick = 0; tick < 4; ++tick) observe(0, 0, 1);
        observe(4, 0, 1);
        if (scenario == 1) next_periods = 2;
        observe(4, 0, 1);   // 335 degrees, opposite inner
        observe(scenario == 2 ? 15 : 0, 0, 1);
        if (scenario == 1 || scenario == 2) {
            assert(MOTION_IsActive() && mission.ring.phase != RING_SEARCH);
            continue;
        }
        assert(mission.ring.phase == RING_SEARCH && !MOTION_IsActive());
        if (scenario == 3) {
            ms += RING_SEARCH_MS;
            observe(0, 0, 0);
            assert(mission.state == TRK_FAULT && MISSION_Diagnostics().stop_reason == 2);
            continue;
        }
        observe(6, 0, 0);
        observe(6, 1, 0);
        assert(mission.state == TRK_ISLAND2_FIND && mission.capture_kind == 3);
    }
    for (unsigned i = 0; i < 2; ++i) {
        enter_single_center(i, true);
        observe(0, 3, 3);
        assert(mission.align == ALIGN_PROBE);
        observe(6, 0, 0);
        assert(mission.align == ALIGN_RECENTER);
        observe(6, 1, 1);
        assert(mission.state == islands[i].find + SECOND_RING);
    }
    enter(TRK_FIND_FINISH);
    assert(observe(6, 1, 1).limit_turn);
    assert(observe(4, 1, 1).limit_turn);
    assert(!observe(4, 1, 1).limit_turn);
    assert(!observe(8, 1, 1).limit_turn);
    assert(!observe(6, 12, 12).limit_turn);
    puts("PASS V2.6D left return, missed tick, bar, timeout, both alignments and exit damping");
}

static void entry_regression(void)
{
    enter_with_mask(TRK_START_TO_DASH, 0);
    observe(0, 17, 17);
    assert(mission.state == TRK_START_TO_DASH);
    observe(0, 1, 1);
    assert(mission.state == TRK_FAULT);
    enter_with_mask(TRK_START_TO_DASH, 0);
    assert(observe(6, 16, 16).reset_steering);
    for (unsigned diff = 3; diff <= 5; diff += 2) {
        enter(TRK_START_TO_DASH);
        observe(1, 57, 57);
        observe(1, 0, diff);
        observe(0, 0, 0);
        assert(target_left == (diff == 3 ? 19 : 25) && target_right == 35);
        observe(0, 0, 2);
        assert(target_left == 25 && target_right == 35);
    }
    for (unsigned mask = 2; mask <= 4; mask += 2) {
        enter(TRK_TASK_CODE);
        observe(6, 41, 41);
        observe(mask, 0, 0);
        assert_speed(observe(0, 0, 0), TASK_CRUISE_PPS);
        assert(mission.gliding && !mission.task.crossing_gap);
        observe(6, 17, 17);
        assert(mission.task.anchored && !mission.gliding);
    }
    puts("PASS V2.6E launch, left wheel differential and both task approach directions");
}

int main(void)
{

    assert(S_CURVE_MIN_CM == 160.0f && ISLAND2_MIN_CM == 185.0f && FINISH_MIN_CM == 95.0f);
    assert(CURVE_SPEED_SCALE == 0.93f && CURVE_EXIT_PPS == 25.5f && ISLAND_MID_ALIGN_CM == 0.0f);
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
    start_dash_side_pull();
    sharp_s_recovery();
    launch_and_glide();
    recognition_speed_outer_sensor();
    bluetooth_pivot_speed();
    early_arc_capture_encoder_paths();
    sign_windows();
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
    task_fast_gap();
    task_approach_gap();
    task_fallbacks();
    task_third_column();
    missed_corner();
    bar_noise();
    double_stripe_min_gap();
    island_entry_sync_and_recovery();
    island2_entry_gaps();
    ring_capture_boundary();
    sweep_checks();
    exit_243();
    exit_sweep_regression();
    stable_241();
    enter(TRK_CURVE_DASH);
    observe(0, 90, 128);
    observe(4, 1, 1);
    observe(4, 3, 3);
    assert(target_left == 23 && target_right == 19);
    assert_speed(observe(6, 1, 1), 21);
    assert_speed(observe(2, 1, 1), 21);
    observe(7, 1, 1);
    observe(14, 1, 1);
    assert(mission.state == TRK_RIGHT_SETTLE);
    puts("PASS V2.4.2 exit centering and sign stop");
    ring_faults();
    late_resume();
    late_stops();
    stage_cruise_limits();
    skewed_left_sign();
    test_marker_guard();
    test_marker_white_until_corner();
    test_marker_single_sensor();
    sign_clear_outer_recovery();
    test_settle();
    test_resume();
    test_stop();
    curve_inside_recovery();
    align_after_arc();
    align_stopped_run();
    align_sweep_limits();
    align_repeated_gaps();
    curve_inward_momentum();
    curve_exit_gate();
    curve_exit_feedback();
    curve_exit_limits();
    link_boost_test();
    island_return_test();
    entry_regression();
    for (unsigned mode = 0; mode < 6; ++mode) {
        enter(TRK_TASK_CODE);
        for (unsigned i=0; i<6; ++i) observe(6,8,8);
        observe(0,0,0);
        observe(mode == 1 ? 1 : 8,23,23);
        assert(mission.task.edge_pending && !mission.task.anchored);
        if (mode == 2) ms += 301;
        if (mode == 3) observe(8,7,7);
        if (mode == 4) next_periods = 2;
        if (mode == 5) observe(1,1,1);
        if (mode == 0) {
            for (unsigned i=0; i<4; ++i) observe(0,0,0);
            assert(mission.recovering);
        }
        observe(4,1,1);
        assert(!mission.task.edge_pending && mission.task.anchored == (mode < 2));
        if (mode >= 2) continue;
        for (unsigned i=0; i<15; ++i) assert(observe(6,1,1).boost_pps == 0);
        observe(15,15,15);
        observe(15,1,1);
        observe(6,1,1);
        observe(6,1,1);
        observe(6,13,13);
        assert(saved_task_code == 2 && task_source == 'E');
    }
    puts("PASS V2.6G both edges, recovery, distance, timeout, missed tick and opposite edge");
    for (unsigned half = 88; half <= 90; ++half) {
        enter(TRK_TASK_CODE);
        for (unsigned i=0; i<6; ++i) observe(6,8,8);
        observe(0,0,0);
        observe(6,17,17);
        for (unsigned i=0; i<8; ++i) observe(6,1,1);
        assert(target_left == 25);
        for (unsigned i=0; i<8; ++i) observe(6,1,1);
        assert(target_left == 30 && target_right == 30);
        observe(0,1,1);
        assert(target_left == 25 && target_right == 25);
        for (unsigned i=0; i<12; ++i) observe(6,1,1);
        assert(target_left == 25 && target_right == 25);
        observe(15,15,half-73);
        observe(15,1,1);
        observe(6,1,1);
        observe(6,1,1);
        observe(6,13,13);
        assert(saved_task_code == 1 && task_source == (half == 88 ? 'M' : 'P'));
    }
    puts("PASS V2.6F task boost, withdrawal and 44/44.5/45 cm ACK boundaries");
    for (unsigned pos = 40; pos <= 48; pos += 8) {
        enter(TRK_TASK_CODE);
        for (unsigned i = 0; i < 6; ++i) observe(6, 10, 10);
        observe(0, 0, 0);
        observe(6, 18, 18);
        observe(15, pos, pos);
        observe(15, 1, 1);
        observe(6, 1, 1);
        observe(6, 1, 1);
        observe(6, 13, 13);
        assert(mission.state == TRK_CURVE_DASH && saved_task_code == (pos == 40 ? 2 : 1));
    }
    for (unsigned fast = 0; fast <= 1; ++fast) {
        enter(TRK_TASK_CODE);
        for (unsigned i = 0; i < 6; ++i) observe(6, 8, 8);
        if (!fast) observe(2, 1, 1);
        observe(0, 0, 0);
        assert(mission.task.crossing_gap == (bool)fast);
        for (unsigned i = 1; i < (fast ? 25U : 19U); ++i) observe(0, 1, 1);
        observe(fast ? 2 : 6, 1, 1);
        assert(mission.task.anchored);
        observe(fast ? 15 : 11, fast ? 30 : 42, fast ? 31 : 43);
        observe(fast ? 15 : 11, 1, 1);
        observe(6, 1, 1);
        observe(6, 1, 1);
        observe(6, 13, 13);
        assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2);
    }
    puts("PASS V2.6C slow and late gap returns plus both position gates");
    enter(TRK_ISLAND2_FIND);
    saved_task_code = 1;
    double_stripe(185);
    observe(6, 2, 2);
    observe(6, 95, 19);
    observe(6, 1, 0);
    assert(mission.state == TRK_ISLAND2_SECOND);
    observe(1, 19, 95);
    observe(0, 0, 2);
    observe(4, 0, 2);
    observe(4, 0, 2);
    observe(0, 0, 1);
    assert(mission.ring.phase == RING_SEARCH);
    observe(6, 1, 0);
    observe(6, 0, 1);
    assert(mission.state == TRK_FIND_FINISH && mission.capture_kind == 3);
    observe(4, 96, 96);
    observe(13, 1, 1);
    assert(mission.line.last_mask == 4);
    assert_speed(observe(0, 1, 1), SIGN_CRUISE_PPS);
    observe(6, 1, 1);
    assert(mission.state == TRK_FIND_FINISH);
    puts("PASS V2.6B final loop and finish guard");
    puts("PASS full lap: PID brake writes, corner fallback, both task codes, bars, resume and ISR stops");
    return 0;
}

