# 光电管循迹传感器模块

## 简介

本文件夹包含光电管循迹传感器的读取代码，用于循迹小车的路径检测。通过读取 4 个光电管传感器的状态，可以判断小车相对于黑线的位置。

## 目录结构

```
光电管/
└── track_app.c         # 光电管读取功能实现
```

## 功能特性

- **4 路传感器**: 支持 4 个光电管传感器同时读取
- **数字信号**: 输出 0/1 数字量（黑线/白线）
- **实时检测**: 可在定时器中断中周期性调用
- **调试输出**: 可选的串口调试信息输出

## 硬件连接

### 传感器引脚分配

| 传感器编号 | MCU 引脚 | 功能 |
|------------|----------|------|
| light[0] | PB4 | 传感器 1 |
| light[1] | PB3 | 传感器 2 |
| light[2] | PA15 | 传感器 3 |
| light[3] | PA12 | 传感器 4 |

### 传感器排列

```
[4]  [3]  [2]  [1]
 左         右
```

## API 说明

### 核心函数

| 函数名 | 功能 | 说明 |
|--------|------|------|
| `light_read()` | 读取传感器值 | 更新全局数组 `light[4]` |

### 全局变量

```c
extern uint8_t light[4];  // 传感器读取值数组
```

- **light[0]**: 最左侧传感器状态（0=检测到黑线，1=白色）
- **light[1]**: 左中传感器状态
- **light[2]**: 右中传感器状态
- **light[3]**: 最右侧传感器状态

> 注意：具体的 0/1 含义取决于传感器类型，可能需要反向理解

## 使用方法

### 在定时器中断中周期性读取

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM2)
    {
        if(++measure_timer20ms % 20 == 0)  // 每 20ms 读取一次
        {
            light_read();  // 读取传感器
            // TODO: 在这里根据 light[] 的值实现你的循迹逻辑
        }
    }
}
```

## 调试方法

### 启用串口调试输出

在 `light_read()` 函数中取消注释调试代码：

```c
void light_read(void)
{
    light[0] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);
    light[1] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    light[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);
    light[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12);

    // 启用调试输出
    my_printf(&huart1,"light:%d,%d,%d,%d\r\n",light[0],light[1],light[2],light[3]);
}
```
