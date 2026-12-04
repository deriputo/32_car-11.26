/**
 ******************************************************************************
 * @file    motor_driver.c
 * @brief   TB6612 电机驱动库源文件
 * @author  XiFeng
 * @date    2025-06-20
 ******************************************************************************
 * @attention
 *
 * 本库专为TB6612电机驱动芯片设计
 * 支持双电机独立控制，实现TB6612的PWM+方向控制模式
 * 支持浮点精度控制，1000级PWM精度
 *
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "motor_driver.h"
#include <math.h>

/* Private typedef -----------------------------------------------------------*/

/* Private define ------------------------------------------------------------*/

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/
static int8_t Motor_ValidateParams(Motor_t *motor);
static int16_t Float_To_Speed1000(float speed);
static uint32_t Speed1000_To_PWM(int16_t speed_1000);
static int8_t Motor_ValidateFloatSpeed(float speed);
static void TB6612_Control(Motor_t* motor, int16_t speed_1000);

/* Exported functions --------------------------------------------------------*/

/**
 * @brief 创建电机实体 (TB6612单PWM通道+双GPIO方向控制)
 */
int8_t Motor_Create(Motor_t *motor,
                    TIM_HandleTypeDef *htim,
                    uint32_t pwm_channel,
                    GPIO_TypeDef *in1_port,
                    uint16_t in1_pin,
                    GPIO_TypeDef *in2_port,
                    uint16_t in2_pin,
                    uint8_t reverse)
{
    // 参数检查
    if (motor == NULL || htim == NULL || in1_port == NULL || in2_port == NULL)
    {
        return -1;
    }

    // 检查PWM通道有效性
    if (pwm_channel != TIM_CHANNEL_1 && pwm_channel != TIM_CHANNEL_2 &&
        pwm_channel != TIM_CHANNEL_3 && pwm_channel != TIM_CHANNEL_4)
    {
        return -1;
    }

    // 初始化硬件配置
    motor->hw.htim = htim;
    motor->hw.pwm_channel = pwm_channel;
    motor->hw.in1_port = in1_port;
    motor->hw.in1_pin = in1_pin;
    motor->hw.in2_port = in2_port;
    motor->hw.in2_pin = in2_pin;

    // 注意：GPIO初始化应由CubeMX生成的MX_GPIO_Init()完成
    // 本函数不重复初始化GPIO，避免覆盖用户配置

    // 初始化电机状态
    motor->speed = 0.0f;
    motor->state = MOTOR_STATE_STOP;
    motor->enable = 1;
    motor->reverse = reverse;

    // 安全的PWM启动顺序：
    // 1. 先设置GPIO为制动状态（IN1=1, IN2=1）
    HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_SET);

    // 2. 设置PWM为0
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.pwm_channel, 0);

    // 3. 最后启动PWM
    HAL_TIM_PWM_Start(motor->hw.htim, motor->hw.pwm_channel);

    return 0;
}

/**
 * @brief 设置电机速度
 */
int8_t Motor_SetSpeed(Motor_t *motor, float speed)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return -1;
    }

    // 浮点速度范围检查
    if (Motor_ValidateFloatSpeed(speed) != 0)
    {
        return -1;
    }

    // 检查电机是否使能
    if (!motor->enable)
    {
        return -1;
    }

    // 保存速度值
    motor->speed = speed;

    // 转换为1000级精度
    int16_t speed_1000 = Float_To_Speed1000(speed);

    // 处理反装电机：反装电机需要将速度取反
    if (motor->reverse)
    {
        speed_1000 = -speed_1000;
    }

    // 调用TB6612控制逻辑
    TB6612_Control(motor, speed_1000);

    // 更新电机状态（使用整数比较避免浮点精度问题）
    if (speed_1000 == 0)
    {
        motor->state = MOTOR_STATE_STOP;
    }
    else if (speed_1000 > 0)
    {
        motor->state = motor->reverse ? MOTOR_STATE_BACKWARD : MOTOR_STATE_FORWARD;
    }
    else
    {
        motor->state = motor->reverse ? MOTOR_STATE_FORWARD : MOTOR_STATE_BACKWARD;
    }

    return 0;
}

/**
 * @brief 停止电机
 */
int8_t Motor_Stop(Motor_t *motor)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return -1;
    }

    // 使用TB6612控制逻辑实现制动
    TB6612_Control(motor, 0);

    // 更新状态
    motor->speed = 0.0f;
    motor->state = MOTOR_STATE_STOP;

    return 0;
}

/**
 * @brief 获取电机状态
 */
MotorState_t Motor_GetState(Motor_t *motor)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return MOTOR_STATE_ERROR;
    }

    return motor->state;
}

/**
 * @brief 使能/失能电机
 */
int8_t Motor_Enable(Motor_t *motor, uint8_t enable)
{
    // 参数检查
    if (Motor_ValidateParams(motor) != 0)
    {
        return -1;
    }

    motor->enable = enable;

    // 如果失能，立即停止电机
    if (!enable)
    {
        // 使用TB6612控制逻辑实现制动
        TB6612_Control(motor, 0);
        motor->speed = 0.0f;
        motor->state = MOTOR_STATE_STOP;
    }

    return 0;
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief 验证电机参数有效性
 * @param motor: 电机实体指针
 * @retval 0: 有效, -1: 无效
 */
static int8_t Motor_ValidateParams(Motor_t *motor)
{
    if (motor == NULL ||
        motor->hw.htim == NULL ||
        motor->hw.in1_port == NULL ||
        motor->hw.in2_port == NULL)
    {
        return -1;
    }

    return 0;
}

/**
 * @brief 将浮点速度转换为1000级精度整数
 * @param speed: 浮点速度值 (-100.0 到 +100.0)
 * @retval 1000级精度整数 (-1000 到 +1000)
 */
static int16_t Float_To_Speed1000(float speed)
{
    return (int16_t)roundf(speed * MOTOR_PRECISION_SCALE);
}

/**
 * @brief 将1000级精度速度转换为PWM比较值 (TB6612)
 * @param speed_1000: 1000级精度速度值 (-1000 到 +1000)
 * @retval PWM比较值 (0 到 MOTOR_PWM_PERIOD)
 * @note TB6612控制原理：
 *       PWM占空比与转速始终成正比，无需反转
 *       方向由IN1/IN2控制，无需最小阈值
 */
static uint32_t Speed1000_To_PWM(int16_t speed_1000)
{
    uint16_t abs_speed = (speed_1000 < 0) ? -speed_1000 : speed_1000;
    if (abs_speed == 0) return 0;

    // 线性映射：1000级精度映射到PWM周期
    uint32_t pwm_value = abs_speed * MOTOR_PWM_PERIOD / MOTOR_MAX_PRECISION;

    // 边界检查
    if (pwm_value > MOTOR_PWM_PERIOD)
    {
        pwm_value = MOTOR_PWM_PERIOD;
    }

    return pwm_value;
}

/**
 * @brief 验证浮点速度参数有效性
 * @param speed: 浮点速度值
 * @retval 0: 有效, -1: 无效
 */
static int8_t Motor_ValidateFloatSpeed(float speed)
{
    return (speed >= MOTOR_SPEED_MIN_FLOAT && speed <= MOTOR_SPEED_MAX_FLOAT) ? 0 : -1;
}

/**
 * @brief TB6612电机控制逻辑
 * @param motor: 电机实体指针
 * @param speed_1000: 1000级精度速度值 (-1000 到 +1000)
 * @note TB6612控制模式：
 *       - 制动模式：IN1=1, IN2=1 (Short Brake)
 *       - 正转模式：IN1=1, IN2=0, PWM控制速度
 *       - 反转模式：IN1=0, IN2=1, PWM控制速度
 *       - 停止模式：IN1=0, IN2=0
 */
static void TB6612_Control(Motor_t* motor, int16_t speed_1000)
{
    uint32_t pwm_val = Speed1000_To_PWM(speed_1000);

    if (speed_1000 == 0)
    {
        // 制动模式：IN1=1, IN2=1 (Short Brake)
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_SET);
        pwm_val = 500;
    }
    else if (speed_1000 > 0)
    {
        // 正转：IN1=1, IN2=0
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_RESET);
    }
    else
    {
        // 反转：IN1=0, IN2=1
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_SET);
    }

    // 设置PWM比较值
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.pwm_channel, pwm_val);
}
