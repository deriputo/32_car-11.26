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
static MissionOutput observe(uint8_t mask, uint32_t dl, uint32_t dr)
{
    for (unsigned i = 0; i < 4; ++i) light[i] = (mask >> i) & 1U;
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

static void cross_dash(void)
{
    lose_line();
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
        assert(observe(narrow ? 2 : 6, 4, 7).reset_steering);
    }
    observe(6, 17, 17);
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
    assert_speed(observe(15, 0, 0), SIGN_CLEAR_PPS);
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

static void start_corner(const TurnPlan *plan, bool narrow_line)
{
    const uint8_t side = plan->right ? RIGHT_90_MASK_WIDE : LEFT_90_MASK_WIDE;
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());
    if (narrow_line) {
        observe(0, 5, 5);
        assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
        assert(!mission.sign_center_seen && !mission.corner_candidate); // 7、8 cm 仅后一拍有效
        next_periods = 2;
        observe(0, 0, 0);
        assert(!mission.sign_center_seen);
        assert_speed(observe(0, 1, 1), SIGN_CLEAR_PPS);
        assert(mission.sign_center_seen && !mission.corner_candidate && !MOTION_IsActive());
    } else {
        assert(observe(6, 6, 6).reset_steering);
    }
    assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER);
    assert_speed(observe(side, 1, 1), CORNER_90_ADVANCE_PPS);
    assert(mission.state == plan->first + TURN_ADVANCE);
    MissionOutput out = observe(0, 2, 2);
    assert(mission.state == plan->first + TURN_PIVOT);
    assert(out.drive == MISSION_WHEELS);
    assert(plan->right ? out.wheels.left > 0 && out.wheels.right == 0 :
                         out.wheels.right > 0 && out.wheels.left == 0);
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
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1);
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
    enter(TRK_TASK_CODE);
    observe(15, (unsigned)TASK_SEARCH_MAX_CM, (unsigned)TASK_SEARCH_MAX_CM);
    uint32_t origin_l = trace.left, origin_r = trace.right;
    observe(15, 1, 1);
    assert(mission.task.on_bar && mission.mark_l == origin_l && mission.mark_r == origin_r);
    assert(mission.task.bar_l == origin_l && mission.task.bar_r == origin_r && task_frames == before);

    first_column();
    observe(6, 22, 23);
    task_fault(before);
    first_column();
    observe(15, 21, 22);
    observe(6, 1, 1);
    task_fault(before);
    first_column();
    observe(15, 22, 23);
    task_fault(before);
    first_column();
    observe(15, 22, 22);
    next_periods = 2;
    observe(15, 1, 1);
    task_fault(before);

    for (unsigned extra = 0; extra <= 1; ++extra) {
        before = task_frames;
        first_column();
        observe(15, 22, 22);
        origin_l = trace.left;
        origin_r = trace.right;
        observe(15, 1, 1);
        assert(mission.task.on_bar && mission.task.bar_l == origin_l && mission.task.bar_r == origin_r);
        assert(task_frames == before);
        observe(6, 8, 9); // 34.5 cm
        assert(mission.state == TRK_TASK_CODE);
        observe(6, 1, extra); // 35.0 / 35.5 cm
        if (extra) task_fault(before);
        else assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2 && task_frames == before + 1);
    }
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
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 1 && task_frames == before + 1);
    before = task_frames;

    enter(TRK_TASK_CODE);
    for (unsigned i = 0; i < 4; ++i) {
        assert(observe(1, 1, 1).drive == MISSION_TRACK);
        assert(observe(1, 1, 1).drive == MISSION_TRACK);
        assert(observe(8, 1, 1).drive == MISSION_TRACK);
        assert(observe(8, 1, 1).drive == MISSION_TRACK);
    }
    observe(6, (unsigned)TASK_SEARCH_MAX_CM, (unsigned)TASK_SEARCH_MAX_CM);
    task_fault(before);

    enter(TRK_TASK_CODE);
    task_bar(14, 2, 1);
    observe(6, 36, 36);
    task_fault(before);

    enter(TRK_TASK_CODE);
    task_bar(7, 2, 2);
    task_bar(14, 4, 1);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == 2 && task_frames == before + 1);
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
    for (unsigned i = 0; i < (unsigned)S_CURVE_MIN_CM; ++i)
        observe(narrow ? (i % 6 == 0 ? 2 : 0) : 6, 1, 1);
    observe(narrow ? 4 : 6, 0, 0);
    assert(mission.state == TRK_TASK_CODE);
    task_bar(15, code == 1 ? 4 : 2, 1);
    if (narrow) {
        for (unsigned i = 0; i < (code == 1 ? 2U : 4U); ++i)
            assert_speed(observe(7, 1, 1), TASK_STRIPE_PPS);
        for (unsigned i = 0; i < 6; ++i) observe(0, 1, 1);
    } else {
        task_bar(7, code == 1 ? 2 : 4, 1);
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
    enter(plan->first);
    see_sign(plan);
    settle(plan);
    flash_and_clear(plan);
    // 一拍接近 8 cm，一拍已达到门槛，单边信号仍属于标志。
    assert_speed(observe(14, 7, 7), SIGN_CLEAR_PPS);
    assert_speed(observe(14, 1, 1), SIGN_CLEAR_PPS);
    assert_speed(observe(14, 1, 1), SIGN_CLEAR_PPS);
    assert(!MOTION_IsActive());
    assert(observe(6, 1, 1).reset_steering);
    observe(14, 1, 1);
    assert(mission.state == TRK_RIGHT_FIND_CORNER);
    next_periods = 2;
    observe(14, 1, 1);
    assert(mission.state == TRK_RIGHT_FIND_CORNER);
    observe(14, 1, 1);
    assert(mission.state == TRK_RIGHT_ADVANCE);
    puts("PASS 2 marker mask held straight across gate; real corner debounced");
}

static void test_marker_single_sensor(void)
{
    for (unsigned i = 0; i < 2; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        const uint8_t outer = plan->right ? 8U : 1U;
        enter(plan->first);
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);

        // 中心线尚未重新出现时，单外侧读数应由 PID 纠偏。
        const MissionOutput out = observe(outer, 7, 7);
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
        observe(6, 6, 6);
        assert(observe(outer, 1, 1).drive == MISSION_TRACK);
        assert(!mission.corner_candidate);
        observe(0, 1, 1);
        observe(0, 1, 1);
        assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());

        // 开放检测后读到相同单外侧信号，才允许全白兜底。
        observe(outer, 1, 1);
        assert(mission.corner_candidate);
        lose_line();
        assert(mission.state == plan->first + TURN_PIVOT);
        finish_corner(plan);
    }
    puts("PASS single outer sensor correction and post-clear pivot fallback on both sides");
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
    observe(6, distance, distance);
    observe(15, 1, 1);
    observe(15, 1, 1);
    observe(6, 1, 1);
    observe(6, 1, 1);
    observe(15, 1, 1);
    observe(15, 1, 1);
}

static void ring(bool right, MissionOutput first)
{
    assert(first.drive == MISSION_WHEELS);
    assert(right ? first.wheels.left > first.wheels.right : first.wheels.right > first.wheels.left);
    // 按 20 ms 采样，外轮 30 pps、内轮约 17.25 pps。
    // 过盲区后，外侧探头和全黑都不能提前结束圆环。
    for (unsigned tick = 1; tick <= 334; ++tick) {
        const unsigned outer = tick * 3 / 5 - (tick - 1) * 3 / 5;
        const unsigned inner = tick * 69 / 200 - (tick - 1) * 69 / 200;
        uint8_t mask = 0U;
        if (tick == 50 || tick == 334) mask = 2U;
        if (tick == 295) mask = 2U; // 约 320 度斜穿，在 330 度盲区内
        if (tick == 318) mask = 8U;
        if (tick == 319) mask = 15U;
        observe(mask, right ? outer : inner, right ? inner : outer);
        if (tick < 334) assert(MOTION_IsActive());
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
                observe(j % 12U == 0U ? 4 : 0, 1, 1);
        }
        double_stripe(narrow ? 0 : (unsigned)plan->min_cm);
        assert(mission.state == plan->find + ENTER_ISLAND);
        ring(right, observe(6, 2, 2));
        assert(mission.state == plan->find + ALIGN_RINGS);
        if (narrow) {
            observe(0, 3, 3);
            MissionOutput sweep = observe(0, 3, 3);
            assert(sweep.wheels.left > sweep.wheels.right);
            assert(observe(2, 1, 1).reset_steering);
            assert(observe(4, 1, 1).drive == MISSION_TRACK && !MOTION_IsActive());
            assert(observe(7, 1, 1).drive == MISSION_TRACK && !MOTION_IsActive());
            ring(!right, observe(4, 0, 0));
        } else {
            ring(!right, observe(6, 4, 4));
        }
        assert(mission.state == plan->next);
    }
    for (unsigned i = 0; i < (unsigned)FINISH_MIN_CM; ++i)
        observe(narrow ? (i % 8U == 0U ? 2 : 0) : 6, 1, 1);
    observe(15, 1, 1);
    observe(15, 1, 1);
    assert(mission.state == TRK_CROSS_FINISH);
    for (unsigned i = 0; i < 14; ++i) observe(i % 4 < 2 ? 15 : 6, 1, 1);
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

static void missed_corner(void)
{
    const unsigned masks[][4] = {{14, 12, 8, 15}, {7, 3, 1, 15}};
    for (unsigned i = 0; i < 2; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        for (unsigned j = 0; j < 4; ++j) {
            enter(plan->first);
            see_sign(plan);
            settle(plan);
            flash_and_clear(plan);
            observe(6, 8, 8);
            observe(masks[i][j], 1, 1);
            lose_line();
            assert(mission.state == plan->first + TURN_PIVOT);
            finish_corner(plan);
        }
    }
}

static void bar_noise(void)
{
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
            observe(6, 35, 35);
            observe(15, 1, 1);
            observe(15, 1, 1);
            if (phase >= TRK_FINISH_SETTLE) observe(6, 14, 14);
            if (phase == TRK_FINISH_FLASH)
                for (unsigned i = 0; i < 10; ++i) observe(6, 0, 0);
            assert(mission.state == phase);
            assert_stop(stop);
        }
    }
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
    assert(observe(4, 0, 1).reset_steering && !mission.launch_seeking);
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
    const uint8_t centers[] = {2, 4, 6};
    for (unsigned i = 0; i < sizeof centers; ++i) {
        enter(TRK_S_CURVE);
        observe(centers[i], 0, 0);
        assert_speed(observe(0, 0, 0), CENTER_WHITE_PPS);
        observe(0, 3, 1);
        assert(actual.wheels.left == CENTER_WHITE_PPS - 2 * MOTION_SYNC_K);
        assert(actual.wheels.right == CENTER_WHITE_PPS + 2 * MOTION_SYNC_K);
        assert(observe(2, 0, 0).reset_steering && !mission.gliding);
    }
    observe(0, 0, 0);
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
    puts("PASS launch geometry, both sweeps, narrow center sync, distance and clock limits");
}

static void curve_boundaries(void)
{
    for (unsigned gap = 0; gap <= 1; ++gap) {
        enter(TRK_CURVE_DASH);
        observe(6, 80, 110);
        lose_line();
        assert(mission.state == TRK_CROSS_CURVE_GAP);
        observe(15, 4, 8);
        assert(mission.state == TRK_CURVE_DASH && mission.curve_sign_streak == 1);
        next_periods = gap ? 2U : 1U;
        observe(15, 1, 1);
        if (gap) {
            assert(mission.state == TRK_CURVE_DASH && mission.curve_sign_streak == 1);
            observe(15, 0, 0);
        }
        assert(mission.state == TRK_RIGHT_SETTLE && actual.drive == MISSION_BRAKE);
    }
    // 首拍标志仍在圆弧盲区。第二拍漏采后仍须在原语调度之前清计数。
    enter(TRK_CURVE_DASH);
    observe(6, 80, 110);
    observe(0, 3, 7);
    observe(0, 0, 0);
    assert(mission.state == TRK_CROSS_CURVE_GAP);
    observe(15, 0, 0);
    assert(mission.curve_sign_streak == 1U && MOTION_IsActive());
    next_periods = 2;
    observe(15, 0, 0);
    assert(mission.curve_sign_streak == 1U && MOTION_IsActive());
    observe(15, 0, 0);
    assert(mission.state == TRK_RIGHT_SETTLE && !MOTION_IsActive() && actual.drive == MISSION_BRAKE);

    enter(TRK_CURVE_DASH);
    observe(15, 69, 111); // 90 cm，左右相差 42 脉冲，约 178 度
    assert(mission.state == TRK_RIGHT_FIND_SIGN && mission.turn_streak == 1U);
    assert(observe(15, 1, 1).drive == MISSION_BRAKE && mission.state == TRK_RIGHT_SETTLE);

    for (unsigned black = 0; black <= 1; ++black) {
        enter(TRK_CURVE_DASH);
        observe(6, 78, 108);
        observe(0, 2, 13); // 差 41 个脉冲，约 174.0 度
        observe(0, 0, 0);
        assert(mission.state == TRK_CROSS_CURVE_GAP && MOTION_IsActive());
        observe(black ? 15 : 0, 0, 1); // 下一格为 178.3 度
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
    puts("PASS curve marker across arc capture, missed sample, active arc cutoff and right-sign handoff");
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
    for (unsigned i = 0; i < 12; ++i) assert_speed(observe(0, 1, 1), CENTER_WHITE_PPS);
    assert(observe(2, 0, 0).reset_steering);
    observe(1, 0, 0);
    lose_line();
    assert(mission.recovering);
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
    observe(0, 26, 26); // 次列离带首拍距首列起点 31 cm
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
    puts("PASS task search recovery, dirty exit, third column, 4.5 cm, 35 cm and stalled clearance");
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
        assert_speed(observe(0, 0, 0), DOUBLE_LINE_PPS);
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
        assert_speed(observe(15, 0, 0), DOUBLE_LINE_PPS);
        assert(mission.state == TRK_ISLAND1_FIND);
    }
    assert(observe(15, 0, 0).drive == MISSION_BRAKE);
    assert(ms - start == CENTER_WHITE_MAX_MS && mission.state == TRK_FAULT);
    assert(left_motor == 0 && right_motor == 0);
}

static void align_faults(void)
{
    for (unsigned stalled = 0; stalled <= 1; ++stalled) {
        enter(TRK_ISLAND1_FIND);
        saved_task_code = 1;
        double_stripe(5);
        ring(false, observe(6, 2, 2));
        observe(0, 6, 6);
        for (unsigned i = 0; i < 60 && mission.state != TRK_FAULT; ++i) {
            assert(mission.state == TRK_ISLAND1_ALIGN && !MOTION_IsActive());
            observe(0, !stalled, !stalled);
        }
        assert(mission.state == TRK_FAULT && actual.drive == MISSION_BRAKE);
    }
    puts("PASS oblique ring capture followed by all white: bounded distance and time");
}

int main(void)
{

    LED_Init();
    PID_Init();
    SYS_Init();
    BT_Init();
    run_course(1, false);
    run_course(2, false);
    full_course_narrow(1);
    full_course_narrow(2);
    puts("PASS four complete laps: wide/narrow, both task codes and ring orders");
    launch_and_glide();
    curve_boundaries();
    narrow_task();
    narrow_handoffs();
    stripe_timeouts();
    align_faults();
    task_boundaries();
    task_noise_and_width();
    task_windows();
    task_third_column();
    missed_corner();
    bar_noise();
    ring_faults();
    late_resume();
    late_stops();
    test_marker_guard();
    test_marker_single_sensor();
    test_settle();
    test_resume();
    test_stop();
    puts("PASS full lap: PID brake writes, corner fallback, both task codes, bars, resume and ISR stops");
    return 0;
}

