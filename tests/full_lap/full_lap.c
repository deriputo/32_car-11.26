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
static unsigned done_frames, final_stage_frames;
static void drain(void)
{
    while (outgoing) {
        const char done[] = "$ACK,AUTO1,DONE*", stage[] = "$ACK,STG1,7*";
        if (length >= sizeof done - 1 && !memcmp(outgoing, done, sizeof done - 1)) ++done_frames;
        if (length >= sizeof stage - 1 && !memcmp(outgoing, stage, sizeof stage - 1)) ++final_stage_frames;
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

static void enter(MissionState state)
{
    command("MODE,IDLE\n");
    if (state != TRK_START_TO_DASH) read_expected_stage_command(state);
    command("MODE,AUTO1\n");
    assert(mission.state == state);
    trace = (MissionSample){0};
    observe(6, 0, 0);
    assert_off();
}

static void lose_line(void)
{
    observe(0, 0, 0);
    observe(0, 0, 0);
}

static void cross_dash(void)
{
    lose_line();
    assert(mission.state == TRK_CROSS_DASH);
    MissionOutput out = observe(6, 4, 4);
    assert(out.drive == MISSION_TRACK && out.reset_steering);
}

static void through_curve(void)
{
    for (unsigned i = 0; i < 8; ++i) {
        observe(3, 9, 9);
        assert(trace.line_error == -2.0f);
        lose_line();
        assert(mission.state == TRK_CROSS_CURVE_GAP);
        assert(observe(6, 4, 7).reset_steering);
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

static void start_corner(const TurnPlan *plan)
{
    const uint8_t side = plan->right ? RIGHT_90_MASK_WIDE : LEFT_90_MASK_WIDE;
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert_speed(observe(side, 1, 1), SIGN_CLEAR_PPS);
    assert(mission.state == plan->first + TURN_FIND_CORNER && !MOTION_IsActive());
    assert(observe(6, 6, 6).reset_steering);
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

static void front_seven(unsigned code)
{
    enter(TRK_START_TO_DASH);
    observe(6, 55, 55);
    cross_dash();
    observe(6, 5, 5);
    cross_dash();
    assert(mission.state == TRK_S_CURVE);
    observe(6, 90, 90);
    assert(mission.state == TRK_TASK_CODE);
    for (unsigned i = 0; i < 3; ++i) {
        uint8_t mask = code == 1 && i == 2 ? 7 : 15;
        observe(mask, 1, 1);
        observe(mask, 1, 1);
        observe(6, 1, 1);
        observe(6, 1, 1);
    }
    observe(6, 15, 15);
    assert(mission.state == TRK_CURVE_DASH && saved_task_code == (int)code);
    through_curve();
    for (unsigned i = 0; i < 3; ++i) {
        const TurnPlan *plan = &turn_plans[i];
        see_sign(plan);
        settle(plan);
        flash_and_clear(plan);
        start_corner(plan);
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
    start_corner(left);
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
        if (tick == 50 || tick == 334) mask = 6U;
        if (tick == 303) mask = 8U;
        if (tick == 304) mask = 15U;
        observe(mask, right ? outer : inner, right ? inner : outer);
        if (tick < 334) assert(MOTION_IsActive());
    }
    assert(actual.reset_steering && !MOTION_IsActive());
}

static void full_course(unsigned code)
{
    const unsigned done_before = done_frames, seven_before = final_stage_frames;
    front_seven(code);
    for (unsigned i = 0; i < 2; ++i) {
        const IslandPlan *plan = &islands[i];
        bool right = i == 0 ? code == 2 : code == 1;
        double_stripe((unsigned)plan->min_cm);
        assert(mission.state == plan->find + ENTER_ISLAND);
        ring(right, observe(6, 2, 2));
        assert(mission.state == plan->find + ALIGN_RINGS);
        ring(!right, observe(6, 4, 4));
        assert(mission.state == plan->next);
    }
    observe(6, 35, 35);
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

int main(void)
{

    LED_Init();
    PID_Init();
    SYS_Init();
    BT_Init();
    full_course(1);
    full_course(2);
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

