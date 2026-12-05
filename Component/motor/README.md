# TB6612 电机驱动库

## 📋 概述

本库专为 TB6612 电机驱动芯片设计，支持双电机独立控制，实现 TB6612 的PWM+方向控制模式，支持浮点精度控制，1000级PWM精度。

## ✨ 核心特性

- 🎯 **PWM+双GPIO控制**：采用1路PWM信号控制速度，2路GPIO控制方向
- 🎛️ **高精度控制**：1000级PWM精度，支持浮点速度设置
- ⚡ **简单直接**：无需复杂配置，PWM占空比与转速成正比
- 🛡️ **可靠制动**：支持Short Brake制动模式，快速停止电机
- 📊 **易于使用**：API简洁明了，无需模式切换和特殊配置

## 🔧 硬件连接

### TB6612 控制原理

**控制方式：** 1路PWM + 2路方向控制GPIO

**控制信号：**
- PWM信号控制电机速度（占空比与转速成正比）
- IN1/IN2两个GPIO控制电机方向和状态

### 控制模式详解

| 模式 | IN1 | IN2 | PWM | 说明 |
|------|-----|-----|-----|------|
| 正转 | 1 | 0 | 调速 | 电机正向旋转，PWM控制速度 |
| 反转 | 0 | 1 | 调速 | 电机反向旋转，PWM控制速度 |
| 制动 | 1 | 1 | - | Short Brake，快速停止 |
| 停止 | 0 | 0 | - | 电机自由滑行 |

**特点：**
- PWM占空比与转速始终成**正比**关系
- 不需要PWM反转计算
- 不需要最小PWM阈值
- 不需要动态切换引脚模式
- STBY引脚直接接VCC（硬件配置）

## ⚙️ STM32CubeMX配置

使用本库前，需要在CubeMX中正确配置GPIO和定时器。

### GPIO配置

#### IN1引脚配置
- **Mode**: GPIO_Output
- **GPIO output level**: Don't care（由代码控制）
- **GPIO mode**: Output Push Pull
- **GPIO Pull-up/Pull-down**: No pull-up and no pull-down
- **Maximum output speed**: Low

#### IN2引脚配置
- **Mode**: GPIO_Output
- **GPIO output level**: Don't care（由代码控制）
- **GPIO mode**: Output Push Pull
- **GPIO Pull-up/Pull-down**: No pull-up and no pull-down
- **Maximum output speed**: Low

### 定时器PWM配置

#### 选择定时器和通道
1. 选择一个定时器（如TIM3）
2. 选择通道配置为 **PWM Generation CHx**

#### 参数配置
- **Prescaler**: 根据所需PWM频率计算（建议20kHz以上）
- **Counter Mode**: Up
- **Counter Period (ARR)**: **999** （重要：ARR = MOTOR_PWM_PERIOD - 1）
- **Internal Clock Division**: No Division
- **auto-reload preload**: Enable

#### PWM模式配置
- **Mode**: PWM mode 1
- **Pulse (CCR)**: 0（初始占空比）
- **Output compare preload**: Enable
- **Fast Mode**: Disable
- **CH Polarity**: High

### 配置示例

本车外接 TB6612FNG，使用 TIM3，双电机配置：

```
定时器: TIM3
- CH1 (PA6): 左电机 PWM
- CH2 (PA7): 右电机 PWM

GPIO:
- PA2: 左电机 IN1 (GPIO_Output)
- PA3: 左电机 IN2 (GPIO_Output)
- PA4: 右电机 IN1 (GPIO_Output)
- PA5: 右电机 IN2 (GPIO_Output)

定时器参数:
- Prescaler: 5（72 MHz 定时器时钟，PWM 频率为 12 kHz）
- ARR: 999
- Pulse: 0
```

### 代码生成后

CubeMX生成代码后，在`main.c`中会自动生成：
- `MX_GPIO_Init()`: GPIO初始化
- `MX_TIM3_Init()`: 定时器初始化

**重要**：这些初始化函数会在`main()`中的`HAL_Init()`之后自动调用，无需手动调用。

## 🎮 使用方法

### 基本使用流程

```c
#include "motor_driver.h"

Motor_t left_motor;
Motor_t right_motor;

void Motor_Init(void)
{
    // 左电机配置
    Motor_Create(&left_motor, &htim3,
                 TIM_CHANNEL_1,                          // PWM通道
                 GPIOA, GPIO_PIN_2,                      // IN1 GPIO
                 GPIOA, GPIO_PIN_3,                     // IN2 GPIO
                 0);                                     // 正装/反装

    // 右电机配置
    Motor_Create(&right_motor, &htim3,
                 TIM_CHANNEL_2,                          // PWM通道
                 GPIOA, GPIO_PIN_4,                     // IN1 GPIO
                 GPIOA, GPIO_PIN_5,                     // IN2 GPIO
                 1);                                     // 正装/反装
}

// 设置电机速度
Motor_SetSpeed(&left_motor, 50.0f);   // 左电机50%速度正转
Motor_SetSpeed(&right_motor, -30.0f); // 右电机30%速度反转

// 停止电机
Motor_Stop(&left_motor);
Motor_Stop(&right_motor);
```

### 硬件接线说明

```
TB6612模块        STM32
-----------      -----------
PWMA      <---   PA6 / TIM3_CH1 (PWM 输出)
AIN1      <---   PA2 (GPIO 输出)
AIN2      <---   PA3 (GPIO 输出)
PWMB      <---   PA7 / TIM3_CH2 (PWM 输出)
BIN1      <---   PA4 (GPIO 输出)
BIN2      <---   PA5 (GPIO 输出)
STBY      --->   VCC (直接接3.3V/5V)
GND       --->   GND
VM        --->   电机电源+
```

**注意事项：**
- STBY引脚必须接VCC才能正常工作
- IN1/IN2配置为普通GPIO输出即可，无需配置为复用功能
- PWM引脚需要配置为定时器复用功能（TIM PWM）

### 速度控制

```c
// 速度范围：-100.0 到 +100.0
// 支持一位小数精度
Motor_SetSpeed(&motor, 0.0f);    // 停止/制动
Motor_SetSpeed(&motor, 25.5f);   // 25.5%速度正转
Motor_SetSpeed(&motor, -50.0f);  // 50%速度反转
Motor_SetSpeed(&motor, 100.0f);  // 100%速度正转
```

## 📊 性能对比

### TB6612 vs DRV8871

| 特性 | TB6612 | DRV8871 |
|------|--------|---------|
| 控制信号 | 1路PWM+2路GPIO | 2路PWM |
| PWM反转 | 不需要 | 快衰减需要 |
| 引脚切换 | 不需要 | 需要动态切换 |
| 最小阈值 | 不需要 | 需要(5%/60%) |
| 衰减模式 | 硬件决定 | 软件可配置 |
| 控制复杂度 | 简单 | 复杂 |
| 适用场景 | 通用应用 | 高性能应用 |

**TB6612优势：**
- 控制逻辑简单直观
- 无需复杂的模式切换
- PWM占空比与转速线性对应
- 适合大多数应用场景

## 🎯 最佳实践

### 平滑加减速

```c
// 平滑加减速实现
void smooth_acceleration(Motor_t* motor, float target_speed)
{
    float current_speed = motor->speed;
    float step = 1.0f;  // 每次调整1%

    while (fabs(current_speed - target_speed) > 0.1f)
    {
        if (current_speed < target_speed)
        {
            current_speed += step;
        }
        else
        {
            current_speed -= step;
        }
        Motor_SetSpeed(motor, current_speed);
        HAL_Delay(10);
    }
}
```

### PID控制集成

```c
// PID控制示例
typedef struct {
    float kp, ki, kd;
    float integral, last_error;
} PID_t;

float PID_Calculate(PID_t* pid, float setpoint, float measured)
{
    float error = setpoint - measured;
    pid->integral += error;
    float derivative = error - pid->last_error;
    pid->last_error = error;

    float output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
    return output;
}

// 使用PID控制电机
void motor_pid_control(Motor_t* motor, PID_t* pid, float target, float current)
{
    float speed = PID_Calculate(pid, target, current);

    // 限制速度范围
    if (speed > 100.0f) speed = 100.0f;
    if (speed < -100.0f) speed = -100.0f;

    Motor_SetSpeed(motor, speed);
}
```

### 双电机同步控制

```c
// 差速转向实现
void differential_drive(Motor_t* left, Motor_t* right, float linear, float angular)
{
    // linear: 线速度 (-100 到 +100)
    // angular: 角速度 (-100 到 +100)

    float left_speed = linear + angular;
    float right_speed = linear - angular;

    // 限制速度范围
    if (left_speed > 100.0f) left_speed = 100.0f;
    if (left_speed < -100.0f) left_speed = -100.0f;
    if (right_speed > 100.0f) right_speed = 100.0f;
    if (right_speed < -100.0f) right_speed = -100.0f;

    Motor_SetSpeed(left, left_speed);
    Motor_SetSpeed(right, right_speed);
}

// 使用示例
differential_drive(&left_motor, &right_motor, 50.0f, 0.0f);    // 直行
differential_drive(&left_motor, &right_motor, 0.0f, 30.0f);    // 原地左转
differential_drive(&left_motor, &right_motor, 50.0f, 20.0f);   // 前进并左转
```

## 🔧 API参考

### Motor_Create
```c
int8_t Motor_Create(Motor_t* motor,
                    TIM_HandleTypeDef* htim,
                    uint32_t pwm_channel,
                    GPIO_TypeDef* in1_port,
                    uint16_t in1_pin,
                    GPIO_TypeDef* in2_port,
                    uint16_t in2_pin,
                    uint8_t reverse);
```
创建电机实体，配置硬件参数

**参数：**
- `motor`: 电机实体指针
- `htim`: PWM定时器句柄
- `pwm_channel`: PWM通道（TIM_CHANNEL_1~4）
- `in1_port`: IN1 GPIO端口
- `in1_pin`: IN1 GPIO引脚
- `in2_port`: IN2 GPIO端口
- `in2_pin`: IN2 GPIO引脚
- `reverse`: 电机安装方向（0-正装，1-反装）

**返回值：** 0-成功，-1-失败

### Motor_SetSpeed
```c
int8_t Motor_SetSpeed(Motor_t* motor, float speed);
```
设置电机速度，支持正反转和浮点精度

**参数：**
- `motor`: 电机实体指针
- `speed`: 速度值（-100.0 到 +100.0）

**返回值：** 0-成功，-1-失败

### Motor_Stop
```c
int8_t Motor_Stop(Motor_t* motor);
```
停止电机，实现制动

### Motor_GetState
```c
MotorState_t Motor_GetState(Motor_t* motor);
```
获取电机当前状态

### Motor_Enable
```c
int8_t Motor_Enable(Motor_t* motor, uint8_t enable);
```
使能/失能电机

## 📝 注意事项

1. **硬件配置**：STBY引脚必须接VCC，否则电机无法工作
2. **PWM周期**：定时器ARR值应为MOTOR_PWM_PERIOD-1（默认999）
3. **GPIO配置**：IN1/IN2配置为普通GPIO输出即可，无需复用功能
4. **速度范围**：浮点速度范围-100.0到+100.0，超出范围返回错误
5. **反装电机**：反装电机通过reverse参数自动处理方向反转

## 🔍 故障排查

### 电机不转

1. 检查STBY引脚是否接VCC
2. 检查电机电源VM是否正常
3. 检查PWM信号是否正常输出
4. 检查IN1/IN2 GPIO电平是否正确

### 转速异常

1. 检查定时器ARR值是否为MOTOR_PWM_PERIOD-1（默认999）
2. 检查PWM频率是否合适（建议20kHz以上）
3. 检查电机电源电压是否正常
4. 检查电机负载是否过大

### 方向错误

1. 使用Motor_Create的reverse参数调整方向
2. 检查IN1/IN2接线是否正确
3. 检查GPIO引脚定义是否正确

## 📖 版本历史

- v2.0 - 2025-06-20
  - 从DRV8871迁移到TB6612
  - 简化控制逻辑，移除衰减模式
  - 移除PWM反转和阈值机制
  - 移除动态引脚模式切换
  - 优化API，提高易用性

## 📄 许可证

本项目基于MIT许可证开源。
