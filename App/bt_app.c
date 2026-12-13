#include "bt_app.h"
#include "mission_app.h"
#include "motor_app.h"
#include "tim_app.h"
#include "usart.h"
#include <string.h>

/* ==================== 缓冲区大小与故障诊断阈值配置 ==================== */
#define RING_SIZE 1024U                          // DMA 发送环形缓冲总字节数（必须为 2 的幂）
#define RING_MASK (RING_SIZE - 1U)               // 环形索引取模掩码
#define FRAME_SIZE 112U                          // 单帧最大长度（同时也是静态 dma_buffer 大小）
#define EVENT_RESERVE 256U                       // 为 $ERR / $ACK 预留的 VIP 空间，遥测不可挤占
#define EVENT_QUEUE_SIZE 16U                     // 待发送的异常事件缓冲槽位数
#define RX_QUEUE_SIZE 8U                         // 蓝牙接收指令队列容量
#define RX_LINE_SIZE 40U                         // 单行指令最大长度（足够容纳 TEST,ARC,R,150,720）
#define UART_IRQ_PRIORITY 2U                     // 串口/DMA 抢占优先级（低于 EXTI=0 和 TIM2=1）
#define STALL_PERIODS (300U / SPEED_SAMPLE_PERIOD_MS) // 连续 300ms(15拍) 无脉冲判堵转
#define SATURATION_PERIODS (STALL_PERIODS + 1U)       // 连续 16 拍 PWM 顶上限且欠速判饱和
#define DEBOUNCE_PERIODS 3U                      // 全白/全黑及各类故障恢复的防抖拍数 (60ms)
#define STALL_PWM 25.0f                          // 判定“已驱动”的最小 PWM 门槛
#define SATURATION_ERROR 10.0f                   // 判定“欠速”的目标-实测最小差值 (pps)

#if BT_REPORT_DIVIDER < 1
#error BT_REPORT_DIVIDER must be positive
#endif

typedef struct {
    uint8_t bytes[FRAME_SIZE];
    uint16_t length;
} Frame;

typedef struct {
    uint32_t ms;
    uint32_t detail;
    BtErrorCode code;
    bool active;
} ErrorEvent;

typedef struct {
    uint8_t streak;
    bool active;
} ErrorFilter;

static uint8_t ring[RING_SIZE];
static uint8_t dma_buffer[FRAME_SIZE];
static volatile uint16_t head, tail;
static volatile bool tx_busy;
static uint32_t report_phase;
static uint32_t episode_missed;
static ErrorFilter errors[BT_ERR_COUNT];
static ErrorEvent pending[EVENT_QUEUE_SIZE];
static uint8_t pending_head, pending_count;
static bool stall_armed_left, stall_armed_right;
volatile BtTxStats bt_tx_stats;

typedef struct {
    BtCommand command;
    uint32_t motion_generation;
} RxSlot;

static uint8_t rx_byte;
static char rx_line[RX_LINE_SIZE];
static uint8_t rx_length;
static bool rx_discard, rx_cr, rx_fault;
static volatile bool stop_pending;
static volatile uint8_t rx_head, rx_tail;
static RxSlot rx_queue[RX_QUEUE_SIZE];
static uint32_t motion_generation;

static const char *const command_names[] = {
    [BT_CMD_SPEED] = "RC,SPD", [BT_CMD_STR] = "TEST,STR",
    [BT_CMD_ARC] = "TEST,ARC", [BT_CMD_TURN] = "TEST,TURN",
    [BT_CMD_SPIN] = "TEST,SPIN",
    [BT_CMD_TEST_TASK] = "TEST,TASK,",
    [BT_CMD_TEST_STAGE] = "TEST,STAGE,",
    [BT_CMD_STOP] = "STOP",
    [BT_CMD_MODE_IDLE] = "MODE,IDLE",
    [BT_CMD_MODE_RC] = "MODE,RC",
    [BT_CMD_MODE_AUTO1] = "MODE,AUTO1",
    [BT_CMD_MODE_AUTO2] = "MODE,AUTO2",
    [BT_CMD_FORWARD] = "RC,F",
    [BT_CMD_REVERSE] = "RC,B",
    [BT_CMD_LEFT] = "RC,L",
    [BT_CMD_RIGHT] = "RC,R",
    [BT_CMD_RC_STOP] = "RC,S",
    [BT_CMD_HEARTBEAT] = "HB",
    [BT_CMD_LED_TEST] = "LED,TEST,",
};

/* ==================== 第一部分：DMA 非阻塞发送队列与临界区锁 ==================== */

static uint32_t lock_uart(void)
{
    // 只屏蔽串口和 DMA 等低优先级中断，编码器和 TIM2 仍可抢占。
    uint32_t saved = __get_BASEPRI();
    __set_BASEPRI_MAX(UART_IRQ_PRIORITY << (8U - __NVIC_PRIO_BITS));
    __DMB();
    return saved;
}

static void unlock_uart(uint32_t saved)
{
    __DMB();
    __set_BASEPRI(saved);
}

/* 从环形队列取出一整帧拷贝到静态 dma_buffer，并启动 HAL_UART_Transmit_DMA（需在锁内调用） */
static void start_tx_locked(void)
{
    if (tx_busy || head == tail || !huart1.hdmatx ||
        HAL_DMA_GetState(huart1.hdmatx) != HAL_DMA_STATE_READY) {
        return;
    }

    // 队列每条记录以长度开头。每次发送一个完整帧，便于统计发送失败。
    uint16_t size = ring[tail];
    uint16_t next = (tail + 1U) & RING_MASK;
    for (uint16_t i = 0; i < size; ++i) {
        dma_buffer[i] = ring[next];
        next = (next + 1U) & RING_MASK;
    }
    if (HAL_UART_Transmit_DMA(&huart1, dma_buffer, size) == HAL_OK) {
        tx_busy = true;
        tail = next;
    }
}

/* 将一帧数据塞入环形发送队列：telemetry=true 时须保留 EVENT_RESERVE 空间给报错/ACK */
static bool enqueue(const Frame *frame, bool telemetry)
{
    bool accepted = false;
    uint32_t saved = lock_uart();
    const uint16_t free_bytes = (tail - head - 1U) & RING_MASK;
    const uint16_t reserve = telemetry ? EVENT_RESERVE : 0U;
    if (free_bytes >= frame->length + 1U + reserve) {
        ring[head] = (uint8_t)frame->length;
        head = (head + 1U) & RING_MASK;
        for (uint16_t i = 0; i < frame->length; ++i) {
            ring[head] = frame->bytes[i];
            head = (head + 1U) & RING_MASK;
        }
        accepted = true;
    }
    start_tx_locked();
    unlock_uart(saved);
    return accepted;
}

void BT_Init(void)
{
    if (huart1.hdmatx == NULL) {
        ++bt_tx_stats.uart_errors;
    }
    // RX 使用 USART1 单字节中断，TX 继续使用 DMA1 Channel 4。
    (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
}

/* ==================== 第二部分：串口指令接收、解析与中断级急停 ==================== */

/* 将解析好的指令写入接收队列；收到 STOP/X 时立刻在中断中刹停并清空历史队列 */
static void publish_command(BtCommandKind kind, uint16_t a, uint16_t b, char dir)
{
    if (kind == BT_CMD_STOP) {
        // 急停不占队列空间，清掉它之前积压的模式和运动命令。
        stop_pending = true;
        rx_tail = rx_head;
        motor_break();
        LED_SetPattern(LED_OFF);
        return;
    }

    if (kind == BT_CMD_RC_STOP) {
        // 松手后忽略队列里比 RC,S 更早的方向，队列满时也保留停车。
        ++motion_generation;
    }
    const uint8_t next = (rx_head + 1U) % RX_QUEUE_SIZE;
    if (next == rx_tail) {
        if (kind != BT_CMD_RC_STOP) {
            return;
        }
        rx_tail = rx_head;
    }
    rx_queue[rx_head] = (RxSlot){{kind, HAL_GetTick(), {a,b}, dir}, motion_generation};
    rx_head = next;
}

// 只接受有限范围的正整数字段，分隔符与整行末尾都必须匹配。
static bool number(const char **cursor, unsigned limit, char end, uint16_t *out)
{
    const char *p = *cursor;
    unsigned value = 0;
    while (*p >= '0' && *p <= '9') {
        value = value * 10U + (unsigned)(*p++ - '0');
        if (value > limit) return false;
    }
    if (!value || *p != end) return false;
    *out = (uint16_t)value;
    *cursor = end ? p + 1 : p;
    return true;
}

/* 解析带数值参数的测试/调速指令（RC,SPD / TEST,STR / TEST,TASK / TEST,SPIN / TEST,ARC / TEST,TURN） */
static void parse_test(const char *p)
{
    uint16_t a = 0, b = 0;
    char dir = 0;
    BtCommandKind kind;
    if (!strncmp(p, "RC,SPD,", 7)) {
        p += 7;
        kind = BT_CMD_SPEED;
        if (!number(&p, 3, 0, &a)) return;
    } else if (!strncmp(p, "TEST,STR,", 9)) {
        p += 9;
        kind = BT_CMD_STR;
        if (!number(&p, 500, 0, &a)) return;
    } else if (!strncmp(p, "TEST,TASK,", 10)) {
        p += 10;
        kind = BT_CMD_TEST_TASK;
        if (!number(&p, 2, 0, &a)) return;
    } else if (!strncmp(p, "TEST,STAGE,", 11)) {
        p += 11;
        kind = BT_CMD_TEST_STAGE;
        if (!number(&p, UINT8_MAX, 0, &a)) return;
    } else if (!strncmp(p, "TEST,SPIN,", 10)) {
        p += 10;
        kind = BT_CMD_SPIN;
        if (!number(&p, 720, 0, &a)) return;
    } else {
        if (!strncmp(p, "TEST,ARC,", 9)) { kind = BT_CMD_ARC; p += 9; }
        else if (!strncmp(p, "TEST,TURN,", 10)) { kind = BT_CMD_TURN; p += 10; }
        else return;
        dir = *p++;
        if ((dir != 'R' && dir != 'L') || *p++ != ',') return;
        if (kind == BT_CMD_ARC) {
            if (!number(&p, 150, ',', &a) || !number(&p, 720, 0, &b)) return;
        } else if (!number(&p, 720, 0, &a)) return;
    }
    publish_command(kind, a, b, dir);
}

/* 收到换行符 '\n' 时解析一整行 ASCII 指令（自动忽略大小写，出错行只放行急停） */
static void complete_line(void)
{
    rx_line[rx_length] = '\0';
    if (!rx_discard && (!strcmp(rx_line, "STOP") || !strcmp(rx_line, "X"))) {
        publish_command(BT_CMD_STOP, 0, 0, 0);
    } else if (!rx_discard && !rx_fault) {
        // UART 出错后的第一行只允许急停，防止残缺行变成运动或模式指令。
        if (rx_length == 10U && !strncmp(rx_line, "LED,TEST,", 9U) &&
            rx_line[9] >= '0' && rx_line[9] <= '7') {
            publish_command(BT_CMD_LED_TEST, rx_line[9] - '0', 0, 0);
        } else if (!strncmp(rx_line, "TEST,", 5) || !strncmp(rx_line, "RC,SPD,", 7)) {
            parse_test(rx_line);
        } else {
            for (uint8_t kind = BT_CMD_MODE_IDLE; kind <= BT_CMD_HEARTBEAT; ++kind) {
                if (!strcmp(rx_line, command_names[kind])) {
                    publish_command((BtCommandKind)kind, 0, 0, 0);
                    break;
                }
            }
        }
    }
    rx_length = 0U;
    rx_discard = false;
    rx_cr = false;
    rx_fault = false;
}

/* USART1 单字节接收中断回调：逐字节拼行，转大写，遇 '\n' 触发 complete_line() */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) {
        return;
    }
    const uint8_t byte = rx_byte;
    const uint32_t rx_errors = HAL_UART_ERROR_PE | HAL_UART_ERROR_NE |
        HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE;
    if ((HAL_UART_GetError(uart) & rx_errors) != 0U) {
        return; // 等 ErrorCallback 清理后重新使能接收。
    }
    (void)HAL_UART_Receive_IT(uart, &rx_byte, 1U);
    if (byte == '\n') {
        complete_line();
    } else if (byte == '\r' && !rx_cr) {
        rx_cr = true;
    } else if (rx_cr || byte < 32U || byte > 126U || rx_length >= RX_LINE_SIZE - 1U) {
        rx_discard = true;
    } else if (!rx_discard) {
        rx_line[rx_length++] = (char)((byte >= 'a' && byte <= 'z') ? byte - ('a' - 'A') : byte);
    }
}

bool BT_StopPending(void)
{
    return stop_pending;
}

bool BT_ApplyDrive(float left, float right)
{
    // UART 急停与成对写入互斥。高优先级的计数和采样仍可抢占。
    const uint32_t saved = lock_uart();
    const bool allowed = !stop_pending;
    if (allowed) {
        motor_set_l(left);
        motor_set_r(right);
    }
    unlock_uart(saved);
    return allowed;
}

void BT_SetLedPattern(LedPattern pattern)
{
    const uint32_t saved = lock_uart();
    if (!stop_pending) LED_SetPattern(pattern);
    unlock_uart(saved);
}

void BT_ServiceLed(void)
{
    const uint32_t saved = lock_uart();
    if (!stop_pending) LED_Task();
    unlock_uart(saved);
}

/* 供主循环 SYS_Task() 消费一条已解析指令（急停优先出队，自动跳过已过时的旧方向指令） */
bool BT_ReadCommand(BtCommand *command)
{
    if (!stop_pending && rx_head == rx_tail && huart1.RxState != HAL_UART_STATE_READY) {
        return false;
    }
    uint32_t saved = lock_uart();
    if (huart1.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
    }
    bool available = stop_pending;
    if (stop_pending) {
        *command = (BtCommand){BT_CMD_STOP, HAL_GetTick(), {0,0}, 0};
        stop_pending = false;
    } else {
        while (rx_tail != rx_head) {
            const RxSlot slot = rx_queue[rx_tail];
            rx_tail = (rx_tail + 1U) % RX_QUEUE_SIZE;
            const bool motion = slot.command.kind >= BT_CMD_FORWARD &&
                                slot.command.kind <= BT_CMD_RIGHT;
            if (!motion || slot.motion_generation == motion_generation) {
                *command = slot.command;
                available = true;
                break;
            }
        }
    }
    unlock_uart(saved);
    return available;
}

/* ==================== 第三部分：HAL 发送完成与串口错误自愈回调 ==================== */

/* DMA 发完一帧后由 USART1 TC 中断回调触发，立刻拉起队列中的下一帧 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1) {
        uint32_t saved = lock_uart();
        tx_busy = false;
        start_tx_locked();
        unlock_uart(saved);
    }
}

/* 串口/DMA 异常回调：清理 ORE/FE 等接收错误并自动重挂接收，防止蓝牙接收假死 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) {
        return;
    }
    uint32_t saved = lock_uart();
    ++bt_tx_stats.uart_errors;
    const uint32_t error = HAL_UART_GetError(uart);
    if (error & (HAL_UART_ERROR_PE | HAL_UART_ERROR_NE | HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE)) {
        rx_fault = true;
        rx_discard = false;
        rx_length = 0U;
        rx_cr = false;
        if (uart->RxState == HAL_UART_STATE_READY) {
            (void)HAL_UART_Receive_IT(uart, &rx_byte, 1U);
        }
    }
    if (tx_busy && (error & HAL_UART_ERROR_DMA)) {
        // HAL 的 DMA 错误路径已结束 TX 状态。清除 DMA 请求，留待主循环重试。
        CLEAR_BIT(uart->Instance->CR3, USART_CR3_DMAT);
        tx_busy = false;
        ++bt_tx_stats.dropped_dma_frames;
    }
    unlock_uart(saved);
}

/* ==================== 第四部分：无浮点字符串格式化与 $ACK 状态回报 ==================== */

static void put(Frame *frame, uint8_t byte)
{
    if (frame->length < FRAME_SIZE) {
        frame->bytes[frame->length++] = byte;
    }
}

static void put_text(Frame *frame, const char *text)
{
    while (*text) {
        put(frame, (uint8_t)*text++);
    }
}

static void put_uint(Frame *frame, uint32_t value)
{
    uint8_t digits[10];
    uint8_t count = 0;
    do {
        digits[count++] = (uint8_t)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    while (count != 0U) {
        put(frame, digits[--count]);
    }
}

static void put_hex(Frame *frame, uint8_t value)
{
    static const char digits[] = "0123456789ABCDEF";
    put(frame, (uint8_t)digits[value >> 4]);
    put(frame, (uint8_t)digits[value & 15U]);
}

/* 定点小数格式化（scale=10 保留1位小数，100 保留2位），避开 newlib-nano 默认不支持 %f 的坑 */
static void put_fixed(Frame *frame, float value, uint32_t scale)
{
    put(frame, ',');
    float scaled = value * scale;
    if (scaled > 2147483000.0f) {
        scaled = 2147483000.0f;
    } else if (scaled < -2147483000.0f) {
        scaled = -2147483000.0f;
    }
    const int32_t fixed = (int32_t)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
    uint32_t magnitude = (uint32_t)fixed;
    if (fixed < 0) {
        put(frame, '-');
        magnitude = (uint32_t)(-fixed);
    }
    put_uint(frame, magnitude / scale);
    put(frame, '.');
    if (scale == 100U) {
        put(frame, (uint8_t)('0' + (magnitude / 10U) % 10U));
    }
    put(frame, (uint8_t)('0' + magnitude % 10U));
}

/* 为正文自动追加 XOR 异或校验和 "*XX\r\n" 并送入 DMA 发送队列 */
static bool send_frame(Frame *frame, bool telemetry)
{
    if (frame->length > FRAME_SIZE - 5U) {
        return false;
    }
    uint8_t checksum = 0;
    for (uint16_t i = 1; i < frame->length; ++i) {
        checksum ^= frame->bytes[i];
    }
    put(frame, '*');
    put_hex(frame, checksum);
    put_text(frame, "\r\n");
    return enqueue(frame, telemetry);
}

static void send_number_ack(const char *prefix, uint8_t value)
{
    Frame frame;
    frame.length = 0;
    put_text(&frame, prefix);
    put_uint(&frame, value);
    (void)send_frame(&frame, false);
}

void BT_Auto1Stage(uint8_t stage) { send_number_ack("$ACK,STG1,", stage); }
void BT_Auto2Stage(uint8_t stage) { send_number_ack("$ACK,STG2,", stage); }
// Single ACK with two zero-padded positions and gap in mm (000 = unavailable).
void BT_TaskCode(uint8_t code, char source, unsigned first, unsigned second, unsigned gap)
{
    Frame frame;
    frame.length = 0;
    put_text(&frame, "$ACK,TASK,");
    put_uint(&frame, code);
    put(&frame, ',');
    put(&frame, source);
    for (unsigned div = 100; div; div /= 10) put(&frame, '0' + first / div % 10);
    for (unsigned div = 100; div; div /= 10) put(&frame, '0' + second / div % 10);
    for (unsigned div = 100; div; div /= 10) put(&frame, '0' + gap / div % 10);
    (void)send_frame(&frame, false);
}

static void send_status_ack(const char *prefix, const char *status)
{
    Frame frame;
    frame.length = 0;
    put_text(&frame, prefix);
    put_text(&frame, status);
    (void)send_frame(&frame, false);
}

void BT_MotionStatus(const char *status) { send_status_ack("$ACK,MOTION,", status); }
void BT_Auto1Status(const char *status) { send_status_ack("$ACK,AUTO1,", status); }
void BT_Auto2Status(const char *status) { send_status_ack("$ACK,AUTO2,", status); }

void BT_SendAck(const BtCommand *command)
{
    Frame frame;
    frame.length = 0;
    put_text(&frame, "$ACK,");
    put_text(&frame, command_names[command->kind]);
    if (command->kind == BT_CMD_LED_TEST || command->kind == BT_CMD_TEST_TASK ||
        command->kind == BT_CMD_TEST_STAGE) {
        put_uint(&frame, command->args[0]);
    }
    // 优先于遥测使用预留空间。队列彻底满时直接丢弃确认，控制动作不受影响。
    (void)send_frame(&frame, false);
}

/* ==================== 第五部分：7 类故障防抖诊断与 $TEL / $ERR 周期上报 ==================== */

/* 将待发送的 $ERR 异常事件队列刷入 DMA 发送缓冲（单拍最多发 4 条，防突刺占满时间） */
static void flush_events(void)
{
    // 限制单次控制周期的格式化工作量。队列满时下个周期重试。
    for (uint8_t sent = 0; sent < 4U && pending_count != 0U; ++sent) {
        const ErrorEvent *event = &pending[pending_head];
        Frame frame;
        frame.length = 0;
        put_text(&frame, "$ERR,");
        put_uint(&frame, event->ms);
        put(&frame, ',');
        put_uint(&frame, event->code);
        put_text(&frame, event->active ? ",1," : ",0,");
        put_uint(&frame, event->detail);
        if (!send_frame(&frame, false)) {
            break;
        }
        pending_head = (pending_head + 1U) % EVENT_QUEUE_SIZE;
        --pending_count;
    }
}

static void update_error(BtErrorCode code, bool condition, uint8_t trigger,
                         uint32_t ms, uint32_t detail)
{
    ErrorFilter *filter = &errors[code];
    if (condition == filter->active) {
        filter->streak = 0;
        return;
    }
    if (++filter->streak < (condition ? trigger : DEBOUNCE_PERIODS)) {
        return;
    }

    filter->active = condition;
    filter->streak = 0;
    if (pending_count == EVENT_QUEUE_SIZE) {
        ++bt_tx_stats.dropped_events;
        return;
    }
    uint8_t index = (pending_head + pending_count) % EVENT_QUEUE_SIZE;
    pending[index] = (ErrorEvent){ms, detail, code, condition};
    ++pending_count;
}

static void update_wheel_errors(const BtWheelSample *wheel, BtErrorCode stall_code,
                                BtErrorCode saturation_code, uint32_t wheel_id,
                                bool gap, bool *armed, uint32_t ms)
{
    const bool driven = wheel->target > 0.0f && wheel->pwm >= STALL_PWM;
    // 脉冲属于上一段时间，前一个控制周期也必须已经输出足够大的 PWM。
    const bool no_motion = driven && *armed && wheel->pulses == 0U;
    *armed = driven;

    if (gap) {
        // 跳过的周期无法证明持续堵转，也无法证明恢复。重新累计连续样本。
        errors[stall_code].streak = 0;
        errors[saturation_code].streak = 0;
        return;
    }

    const bool saturated = wheel->target > 0.0f && wheel->pwm >= wheel->pwm_limit &&
                           wheel->target - wheel->speed > SATURATION_ERROR;
    update_error(stall_code, no_motion, STALL_PERIODS, ms, wheel_id);
    update_error(saturation_code, saturated, SATURATION_PERIODS, ms, wheel_id);
}

static uint8_t update_errors(const BtControlSample *sample, uint32_t ms)
{
    const bool white = sample->detected == 0U;
    const bool black = sample->detected == 4U;
    const bool gap = sample->periods > 1U;
    if (gap) {
        episode_missed += sample->periods - 1U;
    }
    update_error(BT_ERR_LINE_WHITE, white, DEBOUNCE_PERIODS, ms, 0U);
    update_error(BT_ERR_LINE_BLACK, black, DEBOUNCE_PERIODS, ms, 4U);
    update_wheel_errors(&sample->left, BT_ERR_STALL_LEFT, BT_ERR_SAT_LEFT,
                        1U, gap, &stall_armed_left, ms);
    update_wheel_errors(&sample->right, BT_ERR_STALL_RIGHT, BT_ERR_SAT_RIGHT,
                        2U, gap, &stall_armed_right, ms);
    update_error(BT_ERR_SAMPLE_GAP, gap, 1U, ms, episode_missed);
    if (!errors[BT_ERR_SAMPLE_GAP].active) {
        episode_missed = 0;
    }

    // TEL 中的循迹位反映本帧传感器状态，使每个无效 line_err 都能被识别。
    uint8_t mask = (white ? 1U : 0U) | (black ? 2U : 0U);
    for (uint8_t code = BT_ERR_STALL_LEFT; code < BT_ERR_COUNT; ++code) {
        if (errors[code].active) {
            mask |= (uint8_t)(1U << (code - 1U));
        }
    }
    return mask;
}

/* 每 20ms 由 PID_Task() 写完电机后调用：执行故障诊断、刷出 $ERR、按分频打包发送 $TEL */
void BT_ReportControl(const BtControlSample *sample)
{
    if (huart1.hdmatx == NULL) {
        return;
    }
    const uint32_t ms = HAL_GetTick();
    const uint8_t mask = update_errors(sample, ms);
    flush_events();

    // 没有新帧时也尝试恢复上次未启动的发送。
    uint32_t saved = lock_uart();
    start_tx_locked();
    unlock_uart(saved);

    const bool due = sample->periods >= BT_REPORT_DIVIDER - report_phase;
    report_phase = (report_phase + sample->periods % BT_REPORT_DIVIDER) % BT_REPORT_DIVIDER;
    if (!due) {
        return;
    }
    Frame frame;
    frame.length = 0;
    put_text(&frame, "$TEL,");
    put_uint(&frame, ms);
    put_fixed(&frame, sample->left.target, 10U);
    put_fixed(&frame, sample->left.speed, 10U);
    put_fixed(&frame, sample->right.target, 10U);
    put_fixed(&frame, sample->right.speed, 10U);
    put_fixed(&frame, sample->left.pwm, 10U);
    put_fixed(&frame, sample->right.pwm, 10U);
    put(&frame, ',');
    for (uint8_t i = 0; i < 4U; ++i) {
        put(&frame, (uint8_t)('0' + ((sample->sensors >> i) & 1U)));
    }
    put_fixed(&frame, sample->line_error, 100U);
    put_fixed(&frame, sample->turn, 10U);
    put_text(&frame, ",0x");
    put_hex(&frame, mask);
    const MissionDiag d = MISSION_Diagnostics();
    put(&frame, ','); put_uint(&frame, d.stage);
    put(&frame, ','); put_uint(&frame, d.angle_deg);
    put(&frame, ','); put_uint(&frame, d.capture_ticks);
    put(&frame, ','); put_uint(&frame, d.stop_reason);
    put(&frame, ','); put_uint(&frame, d.capture_kind);
    put(&frame, ','); put_uint(&frame, d.recovering);
    if (!send_frame(&frame, true)) {
        ++bt_tx_stats.dropped_tel;
    }
}
