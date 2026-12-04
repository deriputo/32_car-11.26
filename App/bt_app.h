#ifndef BT_APP_H
#define BT_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifndef BT_REPORT_DIVIDER
#define BT_REPORT_DIVIDER 2U  // 2 = 40 ms, 1 = 20 ms
#endif

typedef enum {
    BT_ERR_LINE_WHITE = 1,
    BT_ERR_LINE_BLACK,
    BT_ERR_STALL_LEFT,
    BT_ERR_STALL_RIGHT,
    BT_ERR_SAMPLE_GAP,
    BT_ERR_SAT_LEFT,
    BT_ERR_SAT_RIGHT,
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
    BT_CMD_LED_TEST, BT_CMD_SPEED, BT_CMD_STR, BT_CMD_ARC, BT_CMD_TURN, BT_CMD_SPIN, BT_CMD_TEST_TASK
} BtCommandKind;

typedef struct {
    BtCommandKind kind;
    uint32_t ms;
    uint16_t args[2];
    char dir;
} BtCommand;

void BT_Init(void);
void BT_MotionStatus(const char *status);
void BT_Auto1Stage(uint8_t stage);
void BT_TaskCode(uint8_t code);
void BT_Auto1Status(const char *status);
void BT_Auto2Stage(uint8_t stage);
void BT_Auto2Status(const char *status);
bool BT_ReadCommand(BtCommand *command);
bool BT_StopPending(void);
bool BT_ApplyDrive(float left, float right);
void BT_SendAck(const BtCommand *command);
void BT_ReportControl(const BtControlSample *sample);

#endif
