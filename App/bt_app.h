#ifndef BT_APP_H
#define BT_APP_H

#include "led_app.h"

#include <stdbool.h>
#include <stdint.h>

#ifndef BT_REPORT_DIVIDER
#define BT_REPORT_DIVIDER 2U  // 2 = 40 ms, 1 = 20 ms
#endif

/* 蓝牙上报的 7 类诊断错误码（按位映射到 $TEL 末尾的 err_mask，位 0~6） */
typedef enum {
    BT_ERR_LINE_WHITE = 1,   // 位 0 (0x01): 四路全白丢线
    BT_ERR_LINE_BLACK,       // 位 1 (0x02): 四路全黑 / 标记线
    BT_ERR_STALL_LEFT,       // 位 2 (0x04): 左轮有 PWM 输出但持续无编码器脉冲
    BT_ERR_STALL_RIGHT,      // 位 3 (0x08): 右轮有 PWM 输出但持续无编码器脉冲
    BT_ERR_SAMPLE_GAP,       // 位 4 (0x10): TIM2 20ms 采样发生漏拍
    BT_ERR_SAT_LEFT,         // 位 5 (0x20): 左轮内环 PWM 持续顶到上限仍欠速
    BT_ERR_SAT_RIGHT,        // 位 6 (0x40): 右轮内环 PWM 持续顶到上限仍欠速
    BT_ERR_COUNT
} BtErrorCode;

typedef struct {
    float target;
    float speed;
    float pwm;
    float pwm_limit;
    uint32_t pulses;
} BtWheelSample;

typedef struct {
    BtWheelSample left;
    BtWheelSample right;
    uint32_t periods;
    uint8_t sensors;  // bit i 对应 light[i]，1 表示压黑线
    uint8_t detected;
    float line_error;
    float turn;
} BtControlSample;

typedef struct {
    uint32_t dropped_tel;
    uint32_t dropped_events;
    uint32_t uart_errors;
    uint32_t dropped_dma_frames;
} BtTxStats;

// 可从调试器读取串口发送统计。
extern volatile BtTxStats bt_tx_stats;

typedef enum {
    BT_CMD_STOP,
    BT_CMD_MODE_IDLE,
    BT_CMD_MODE_RC,
    BT_CMD_MODE_AUTO1,
    BT_CMD_MODE_AUTO2,
    BT_CMD_FORWARD,
    BT_CMD_REVERSE,
    BT_CMD_LEFT,
    BT_CMD_RIGHT,
    BT_CMD_RC_STOP,
    BT_CMD_HEARTBEAT,
    BT_CMD_LED_TEST, BT_CMD_SPEED, BT_CMD_STR, BT_CMD_ARC, BT_CMD_TURN, BT_CMD_SPIN, BT_CMD_TEST_TASK, BT_CMD_TEST_STAGE
} BtCommandKind;

typedef struct {
    BtCommandKind kind;
    uint32_t ms;
    uint16_t args[2];
    char dir;
} BtCommand;

/* 蓝牙对外 API：初始化、各类状态上报、指令出队、急停互斥写入左右轮驱动 */
void BT_Init(void);
void BT_MotionStatus(const char *status);       // 空地测试原语结束回报：$ACK,MOTION,<DONE/LINE/TIMEOUT/FAULT>
void BT_Auto1Stage(uint8_t stage);              // 单圈阶段切换回报：$ACK,STG1,<编号>
void BT_TaskCode(uint8_t code, char source, unsigned first, unsigned second, unsigned gap);                 // 锁定任务码回报：$ACK,TASK,<1/2>
void BT_Auto1Status(const char *status);        // 单圈当前实现的终态回报：$ACK,AUTO1,<DONE/FAULT>
void BT_Auto2Stage(uint8_t stage);              // 第二段阶段切换回报：$ACK,STG2,<编号>
void BT_Auto2Status(const char *status);        // 第二段终态回报：$ACK,AUTO2,<DONE/FAULT>
bool BT_ReadCommand(BtCommand *command);        // 从接收队列取出一条指令（急停优先插队）
bool BT_StopPending(void);                      // 查询是否已触发待处理的急停
bool BT_ApplyDrive(float left, float right);    // 屏蔽低优先级 UART 中断后成对写左右轮，防急停覆盖
// 灯光与急停共用串口临界区，防止主循环覆盖中断里的灭灯。
void BT_SetLedPattern(LedPattern pattern);
void BT_ServiceLed(void);
void BT_SendAck(const BtCommand *command);      // 回复指令确认帧 $ACK,...
void BT_ReportControl(const BtControlSample *sample); // 20ms 控制周期结束时做故障诊断并按分频上报 $TEL

#endif
