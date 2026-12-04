/**
 ******************************************************************************
 * @file    motor_driver.h
 * @brief   TB6612 电机驱动库头文件
 * @author  XiFeng
 * @date    2025-06-20
 ******************************************************************************
 * @attention
 *
 * 本库专为TB6612电机驱动芯片设计
 * 支持双电机独立控制，实现TB6612的PWM+方向控制模式
 * 支持浮点精度控制，1000级PWM精度
 *
 * @attention 线程安全性：
 *            - 本库不是线程安全的，不应在中断服务程序中直接调用
 *            - GPIO操作非原子操作，可能被中断打断导致状态不一致
 *            - 多线程环境需要用户自行加锁保护
 *            - 建议在单一任务/线程中调用所有控制函数
 *            - 如需在中断中控制，建议使用标志位+主循环轮询方式
 *
 * === TB6612控制原理 ===
 *
 * TB6612采用1路PWM + 2路方向控制GPIO：
 *
 * 控制方式：
 * - 正转：IN1=1, IN2=0, PWM控制速度
 * - 反转：IN1=0, IN2=1, PWM控制速度
 * - 制动：IN1=1, IN2=1 (Short Brake)
 * - 停止：IN1=0, IN2=0
 *
 * 特点：
 * - PWM占空比与转速始终成正比（无需反转）
 * - 不需要最小PWM阈值
 * - 不需要PWM/GPIO模式动态切换
 * - STBY引脚直接接VCC（用户硬件配置）
 *
 * 使用示例：
 * Motor_Create(&motor, &htim1, ...);
 * Motor_SetSpeed(&motor, 50.0f);  // 设置50%速度，实际获得50%转速
 *
 ******************************************************************************
 */

#ifndef __MOTOR_DRIVER_H__
#define __MOTOR_DRIVER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 电机状态枚举
 */
typedef enum {
    MOTOR_STATE_STOP = 0,     // 停止/制动
    MOTOR_STATE_FORWARD,      // 正转
    MOTOR_STATE_BACKWARD,     // 反转
    MOTOR_STATE_ERROR         // 错误
} MotorState_t;

/**
 * @brief 电机硬件配置结构体 (TB6612单PWM通道+双GPIO方向控制)
 */
typedef struct {
    TIM_HandleTypeDef* htim;        // PWM定时器句柄
    uint32_t pwm_channel;           // PWM通道 (单通道)
    GPIO_TypeDef* in1_port;         // IN1 GPIO端口
    uint16_t in1_pin;               // IN1 GPIO引脚
    GPIO_TypeDef* in2_port;         // IN2 GPIO端口
    uint16_t in2_pin;               // IN2 GPIO引脚
} MotorHW_t;

/**
 * @brief 电机驱动实体结构体
 */
typedef struct {
    MotorHW_t hw;                   // 硬件配置
    float speed;                    // 当前速度 (-100.0 到 +100.0)
    MotorState_t state;             // 当前状态
    uint8_t enable;                 // 使能标志
    uint8_t reverse;                // 电机安装方向 (0-正装, 1-反装)
} Motor_t;

/* Exported constants --------------------------------------------------------*/

/* === 硬件配置宏定义 === */
#define MOTOR_PWM_PERIOD        1000      // PWM周期 (ARR值 + 1)

/* === 浮点速度范围宏定义 === */
#define MOTOR_SPEED_MAX_FLOAT   100.0f  // 浮点最大速度
#define MOTOR_SPEED_MIN_FLOAT   -100.0f // 浮点最小速度

/* === 精度控制宏定义 === */
#define MOTOR_MAX_PRECISION     1000    // 最大精度值 (1000级)
#define MOTOR_PRECISION_SCALE   10      // 精度倍数 (浮点转1000级)

/* Exported macros -----------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/**
 * === TB6612电机驱动库使用指南 ===
 *
 * 1. 基本使用流程：
 *    Motor_t motor;
 *    Motor_Create(&motor, &htim1, ...);     // 创建电机实体
 *    Motor_SetSpeed(&motor, speed);         // 设置速度
 *
 * 2. 控制原理：
 *    - 1路PWM控制速度，占空比与转速成正比
 *    - 2路GPIO控制方向（IN1/IN2）
 *    - 无需关心PWM反转和模式切换
 *
 * 3. 硬件连接：
 *    - STBY引脚直接接VCC（用户硬件配置）
 *    - IN1/IN2连接MCU GPIO
 *    - PWM连接定时器PWM输出
 *
 * 4. 最佳实践：
 *    - 简单直接的速度控制
 *    - 无需特殊配置和模式设置
 */

/**
 * @brief 创建电机实体 (TB6612单PWM通道+双GPIO方向控制)
 * @param motor: 电机实体指针
 * @param htim: PWM定时器句柄
 * @param pwm_channel: PWM通道 (TIM_CHANNEL_1~4)
 * @param in1_port: IN1 GPIO端口
 * @param in1_pin: IN1 GPIO引脚
 * @param in2_port: IN2 GPIO端口
 * @param in2_pin: IN2 GPIO引脚
 * @param reverse: 电机安装方向 (0-正装, 1-反装)
 * @retval 0: 成功, -1: 参数错误
 *
 * @attention 使用前必须在CubeMX中配置（或手动初始化）：
 *            1. GPIO端口时钟已使能
 *            2. IN1/IN2引脚配置为GPIO_Output模式（推挽输出，无上下拉）
 *            3. PWM定时器已配置并初始化
 *            4. PWM通道配置为PWM Generation模式
 *            5. 定时器ARR值必须与MOTOR_PWM_PERIOD一致（默认999）
 *
 * @note 初始化行为：
 *       - 本函数不会重复初始化GPIO，避免覆盖CubeMX配置
 *       - 自动设置初始状态为制动模式（IN1=1, IN2=1, PWM=0）
 *       - 自动启动PWM通道
 */
int8_t Motor_Create(Motor_t* motor,
                    TIM_HandleTypeDef* htim,
                    uint32_t pwm_channel,
                    GPIO_TypeDef* in1_port,
                    uint16_t in1_pin,
                    GPIO_TypeDef* in2_port,
                    uint16_t in2_pin,
                    uint8_t reverse);

/**
 * @brief 设置电机速度
 * @param motor: 电机实体指针
 * @param speed: 速度值 (-100.0 到 +100.0)
 *               正数为正转，负数为反转，0.0为停止
 *               支持一位小数精度，如50.5
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_SetSpeed(Motor_t* motor, float speed);

/**
 * @brief 停止电机
 * @param motor: 电机实体指针
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_Stop(Motor_t* motor);

/**
 * @brief 获取电机状态
 * @param motor: 电机实体指针
 * @retval 电机状态
 */
MotorState_t Motor_GetState(Motor_t* motor);

/**
 * @brief 使能/失能电机
 * @param motor: 电机实体指针
 * @param enable: 1-使能, 0-失能
 * @retval 0: 成功, -1: 参数错误
 */
int8_t Motor_Enable(Motor_t* motor, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_DRIVER_H__ */
