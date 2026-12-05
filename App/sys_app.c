#include "sys_app.h"
#include "motion_app.h"
#include "mission_app.h"
#include <math.h>
#include "bt_app.h"
#include "led_app.h"
#include "motor_app.h"
#include "pid_app.h"
#include "main.h"

/* 遥控看门狗超时时长 & 三档调速表（RC,SPD,1/2/3 分别对应慢/中/快） */
#define RC_TIMEOUT_MS 400U
static const float gear_pps[] = {25.0f, 45.0f, 70.0f};  // 遥控前进的闭环目标轮速 (pps)
// 实车 35% 无法起步，后退与原地转向使用以下开环占空比初值。
static const float gear_pwm[] = {50.0f, 60.0f, 70.0f};
static unsigned gear = 1;                      // 默认中档 (索引 1)
static BtCommandKind direction = BT_CMD_RC_STOP;

float SYS_ForwardTarget(void)
{
    return direction == BT_CMD_FORWARD ? gear_pps[gear] : 0;
}

volatile int saved_task_code;
static SysMode mode;
static uint32_t last_rc_ms;
static bool link_lost;
static bool neutral_required;
static float manual_left, manual_right;

static void brake(void)
{
    direction = BT_CMD_RC_STOP;
    motor_break();
    PID_ResetControllers();
    manual_left = 0.0f;
    manual_right = 0.0f;
}

/* 统一模式切换入口：先刹车灭灯、取消当前任务/动作，再按新模式初始化 */
static void enter_mode(SysMode next, uint32_t now)
{
    brake();
    BT_SetLedPattern(LED_OFF);
    if (mode == SYS_MODE_AUTO1) MISSION_CancelAuto1();
    else MOTION_Abort();
    mode = next;
    link_lost = false;
    neutral_required = false;
    last_rc_ms = now;
    if (mode == SYS_MODE_AUTO1) MISSION_StartAuto1();
    if (mode == SYS_MODE_RC) BT_SetLedPattern(LED_BOTH_ON);
}

void SYS_Init(void)
{
    enter_mode(SYS_MODE_IDLE, HAL_GetTick());
}

SysMode SYS_GetMode(void)
{
    return mode;
}

void SYS_GetManualPwm(float *left, float *right)
{
    *left = manual_left;
    *right = manual_right;
}

/* 遥控断连看门狗：超过 400ms 无有效指令/心跳则刹车、要求中立恢复，并开启 0.2s 快闪 */
static void check_watchdog(uint32_t now)
{
    if (mode == SYS_MODE_RC && !link_lost && now - last_rc_ms >= RC_TIMEOUT_MS) {
        brake();
        link_lost = true;
        neutral_required = true;
        BT_SetLedPattern(LED_LINK_LOST);
    }
}

/* 处理遥控模式下的方向、心跳与调速指令（非 RC 模式下全部忽略） */
static void handle_remote(const BtCommand *command, uint32_t now)
{
    if (mode != SYS_MODE_RC) {
        return;
    }
    if (command->kind == BT_CMD_RC_STOP) {
        brake();
    }
    if (now - command->ms >= RC_TIMEOUT_MS) {
        return;
    }

    last_rc_ms = command->ms;
    if (link_lost) {
        link_lost = false;
        BT_SetLedPattern(LED_BOTH_ON);
    }
    if (command->kind == BT_CMD_HEARTBEAT || command->kind == BT_CMD_RC_STOP) {
        // 先收到中立指令才能重新起步，避免断连前持续重发的方向自动恢复。
        neutral_required = false;
        if (command->kind == BT_CMD_RC_STOP) {
            BT_SendAck(command);
        }
        return;
    }
    BtCommandKind requested = command->kind;
    if (requested == BT_CMD_SPEED) {
        gear = command->args[0] - 1U;
        BT_SendAck(command);
        requested = direction;
    }
    if (neutral_required || BT_StopPending()) {
        return;
    }

    if (requested == BT_CMD_RC_STOP) return;
    if (requested != direction) brake();
    direction = requested;
    const float RC_PWM = gear_pwm[gear];
    switch (requested) {
    case BT_CMD_FORWARD: return; // PID_Task 每 20 ms 更新两轮闭环输出
    case BT_CMD_REVERSE: manual_left = -RC_PWM; manual_right = -RC_PWM; break;
    case BT_CMD_LEFT: manual_left = -RC_PWM; manual_right = RC_PWM; break;
    case BT_CMD_RIGHT: manual_left = RC_PWM; manual_right = -RC_PWM; break;
    default: return;
    }
    (void)BT_ApplyDrive(manual_left, manual_right);
}

void SYS_Task(void)
{
    BtCommand command;
    // 先处理急停。每轮最多消费一批短指令，留时间给控制采样和转向灯。
    for (uint8_t count = 0U; count < 8U && BT_ReadCommand(&command); ++count) {
        if (command.kind == BT_CMD_STOP) {
            enter_mode(SYS_MODE_ESTOP, HAL_GetTick());
            BT_SendAck(&command);
            continue;
        }

        const uint32_t now = HAL_GetTick();
        check_watchdog(now);
        switch (command.kind) {
        case BT_CMD_MODE_IDLE:
            enter_mode(SYS_MODE_IDLE, now);
            break;
        case BT_CMD_MODE_RC:
            enter_mode(SYS_MODE_RC, command.ms);
            break;
        case BT_CMD_MODE_AUTO1:
            enter_mode(SYS_MODE_AUTO1, now);
            break;
        case BT_CMD_MODE_AUTO2:
            enter_mode(SYS_MODE_AUTO2, now);
            break;
        case BT_CMD_TEST_STAGE:
            if (mode != SYS_MODE_IDLE || MOTION_IsActive() ||
                !MISSION_SelectStartStage(command.args[0])) continue;
            break;
        case BT_CMD_TEST_TASK:
            if (mode != SYS_MODE_IDLE || MOTION_IsActive()) continue;
            saved_task_code = command.args[0];
            break;
        case BT_CMD_STR:
        case BT_CMD_ARC:
        case BT_CMD_TURN:
        case BT_CMD_SPIN:
            if (mode != SYS_MODE_IDLE || MOTION_IsActive()) continue;
            bool started;
            if (command.kind == BT_CMD_STR)
                started = MOTION_StartStraight(MOTION_STRAIGHT_PPS,
                    (uint32_t)ceilf(command.args[0] * WHEEL_PULSES_PER_CM), false, 0);
            else if (command.kind == BT_CMD_ARC)
                started = MOTION_StartArc(command.dir == 'R', command.args[0], command.args[1],
                                          MOTION_OUTER_PPS, false, 0);
            else
                started = MOTION_StartTurn(command.kind == BT_CMD_SPIN || command.dir == 'R',
                    command.args[0], command.kind == BT_CMD_SPIN, false, 0);
            if (!started) continue;
            PID_ResetControllers();
            break;
        case BT_CMD_LED_TEST:
            if (mode != SYS_MODE_IDLE || command.args[0] >= LED_PATTERN_COUNT) {
                continue;
            }
            BT_SetLedPattern((LedPattern)command.args[0]);
            break;
        default:
            handle_remote(&command, now);
            continue;
        }
        BT_SendAck(&command);
    }
    check_watchdog(HAL_GetTick());
}
