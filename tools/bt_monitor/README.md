# 小车蓝牙遥测上位机

适用于项目中的 STM32F103 固件。PC 接收遥测和告警，也可发出阶段 1 的模式、遥控和急停指令。串口默认 **115200 / 8N1，无流控**，默认遥测周期 **40 ms**。波特率要与蓝牙模块的串口数据模式一致。

## 安装和启动

进入本目录后在 PowerShell 执行：

~~~powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py
~~~

1. 在 Windows 配对支持经典蓝牙 SPP 的模块。找到与模块对应的**出站 COM 口**，可通过 Windows 的蓝牙 COM 端口设置或设备管理器确认。HC-05/06、JDY-31 的配对码和数据模式波特率以模块配置为准。
2. 打开上位机，刷新串口，选择对应 COM 口及 115200。保持遥测周期为 40 ms。若固件的 <code>BT_REPORT_DIVIDER</code> 改为 1，同时在界面选 20 ms。关闭占用该 COM 的串口助手后再连接。
3. 状态栏显示有效 TEL 与 ERR 总帧率、累计帧数、校验失败、格式错误和估算丢帧。仅凭两帧的 MCU 时间差估算 TEL 丢帧，因此无法区分固件发送队列丢弃、蓝牙链路损坏和控制丢拍。界面丢弃计数独立统计。固件的实际发送统计可通过调试器读 <code>bt_tx_stats</code>。
4. 勾选“叠加左右 PWM”可显示右侧 PWM 刻度。暂停只冻结曲线，串口、告警和录制继续。偏线误差无效时图上留空。告警徽章的次数是本次连接实际接收的触发事件数。
5. 点击“开始录制”即建立带时间戳的 CSV。停止录制、断开连接或关闭窗口会保存并关闭文件。Windows 有 E 盘时保存到 <code>E:\Codex\32_car 11.26\outputs\bt-recordings</code>，其他环境保存到用户目录下的 <code>Codex/32_car 11.26/outputs/bt-recordings</code>。界面显示实际路径。CSV 列顺序与 TEL 一致，<code>sensors</code> 存储四字符文本，导入 Excel 时可将该列指定为文本以保留前导零。

## 阶段 1 模式与指令

手机串口 App 发送 ASCII，设置行尾为 LF 或 CRLF，无需加校验，大小写均可。回复为带 XOR 的 <code>$ACK,命令*XX\r\n</code>。用上位机时，点击“进入遥控”并等待确认，然后按住 W/A/S/D 或鼠标方向按钮。按住时每 100 ms 发方向，松开或窗口失焦时发 <code>RC,S</code>。应用有焦点且遥控松手时每 100 ms 发 <code>HB</code>。空格键或红色按钮发 <code>STOP</code>。没有收到确认时可重新点击模式按钮。

| 指令 | 起效方式 |
| --- | --- |
| <code>STOP</code> / <code>X</code> | 所有模式都能急停。USART1 收到完整指令后立即写入电机制动，主循环优先取消运动和灯光并锁定急停。回复 <code>ACK,STOP</code>。 |
| <code>MODE,IDLE</code> | 双灯熄灭，停车待命，也是上电默认模式。 |
| <code>MODE,RC</code> | 双灯常亮并停车，等待方向。 |
| <code>MODE,AUTO1</code> | 双灯熄灭，启动第一段自主任务，并重新读取地面任务码。 |
| <code>MODE,AUTO2</code> | 从 B 框启动第二段，使用已保存的地面任务码。任务码无效时停车并报故障。 |
| <code>TEST,TASK,1</code> / <code>TEST,TASK,2</code> | 待命且没有标定动作时设置任务码，仅供独立试跑第二段。 |
| <code>RC,F</code> / <code>RC,B</code> | 遥控模式下前进／后退。 |
| <code>RC,L</code> / <code>RC,R</code> | 遥控模式下原地左转／右转，两轮反向。 |
| <code>RC,S</code> | 遥控模式下松手刹车。 |
| <code>HB</code> | 遥控中立心跳，刷新看门狗。 |
| <code>LED,TEST,0</code> 到 <code>LED,TEST,7</code> | 待命模式下测试灯光。 |

方向和 HB 不回复 ACK，避免重复心跳挤占遥测。自动模式中忽略全部 <code>RC,*</code> 和 <code>HB</code>。遥控模式持续 400 ms 没有收到有效遥控指令或 HB 就刹车并同步快闪。通信恢复后先发 <code>HB</code> 或 <code>RC,S</code> 确认中立，再发新方向；持续重发的旧方向不会重新启动电机。遥控驱动挡位默认 35 PWM，此阶段只在固件中配置。

| 灯光 ID | 实际效果 |
| --- | --- |
| 0 | 双灭 |
| 1 | 双常亮 |
| 2 | 双灯同步 200 ms 亮、200 ms 灭，循环 |
| 3 | 左灯 500 ms 亮、500 ms 灭，重复两次，右灯灭 |
| 4 | 右灯 500 ms 亮、500 ms 灭，重复两次，左灯灭 |
| 5 | 双灯同步 500 ms 亮、500 ms 灭，重复两次 |
| 6 | 左灯先闪两次，右灯再闪两次 |
| 7 | 右灯先闪两次，左灯再闪两次 |

PC14 默认左灯，PC15 默认右灯；默认低电平点亮。可用 <code>TURN_LED_SWAP_LR</code> 和 <code>TURN_LED_ACTIVE_LEVEL</code> 调整。有限灯光序列结束后自动双灭，<code>LED_IsComplete()</code> 置位，切换新灯光时清除。

### 3 分钟台架验收

1. **第 1 分钟，极性和灯。** 车轮架空、连接串口。上电应双灭且停车。将四路探头在白底和黑线间切换，确认状态从 0 变到 1。发 <code>MODE,IDLE</code>、<code>LED,TEST,3</code>、<code>LED,TEST,4</code>，确认左右各自闪两次。
2. **第 2 分钟，遥控和超时。** 发 <code>MODE,RC</code>，应双常亮且停车。按住 W 再松开，车轮应停止。用手机每 100 ms 发 <code>RC,F</code> 后停止发送，不发 <code>RC,S</code>；最后一条后约 400 ms 应制动，双灯 0.2 s 亮、0.2 s 灭。先发 <code>HB</code> 验证只恢复灯，随后再发 <code>RC,F</code> 才允许运动。
3. **第 3 分钟，急停优先级。** 把黑线对准中间传感器并发 <code>MODE,AUTO1</code>，车轮应开始循迹驱动。发 <code>RC,B</code> 验证不会反转，然后按空格或发送 <code>STOP</code>，应立即制动。再发方向验证仍停，显式发 <code>MODE,RC</code> 才退出急停。也可在 <code>LED,TEST,6</code> 闪灯中发 <code>X</code>，检查灯光立即取消。

## 第一段自主状态

上位机显示 <code>ACK,STG1,编号</code> 对应的阶段。<code>ACK,TASK,1</code> 或 <code>ACK,TASK,2</code> 表示任务码已锁定。A 框停车并完成灯光后，设备发送 <code>ACK,AUTO1,DONE</code>。断口盲走到上限仍未捕线、运动原语超时或停车后未能稳定时，设备停车、熄灯并发送 <code>ACK,AUTO1,FAULT</code>。

开始试跑前，按场地实测尺寸调整 <code>App/mission_app.h</code> 中的起步距离、断口上限、任务码窗口、G3 半径、右转对轴距离和 A 框入框距离。角灯亮起前要求连续约 200 ms 无编码器脉冲。正式交接应等第一段显示已完成后再切换遥控。中途切走会取消第一段。

## 第二段自主状态

上位机分别显示 STG1 和 STG2。第二段用 <code>ACK,STG2,编号</code> 上报阶段，终点双灯结束后发 <code>ACK,AUTO2,DONE</code>。任务码无效、捕线动作达到上限仍未捕线、原语超时、编码器显示方向异常或单轮未参与应由双轮完成的动作时，以及停车迟迟无法稳定时，车辆制动并发送 <code>ACK,AUTO2,FAULT</code>。

独立联调时发 <code>MODE,IDLE</code>、<code>TEST,TASK,1</code> 或 <code>TEST,TASK,2</code>，把车在 B 框摆正后再发 <code>MODE,AUTO2</code>。正式跑赛道时，任务码由第一段地面横条写入。第二段依次经过 G4、左直角、入口 E、双岛、出口 X、G5 和终点 T。掉头捕获纵向线后须再次连续 200 ms 无编码器脉冲才会闪终点灯。

左右岛的半径、圈角和衔接距离都在 <code>App/mission_app.h</code>。按赛图左岛顺时针对应右转圆，右岛逆时针对应左转圆。边界和尺寸以实测为准。

## 固件自检

1. 双向蓝牙需要交叉连接：模块 RX 接 PB6（USART1 TX），模块 TX 接 PB7（USART1 RX），并共地。使信号电平与模块要求匹配。确保电机在测试时不会带动车辆移动。
2. 上电，用蓝牙 COM 串口助手或兼容 3.3 V 的 USB 串口接 PB6，以 115200、8N1 检查带 CRLF 的 <code>$TEL</code>。正常每秒约 25 条，<code>ms</code> 每帧约增加 40。可分别移动四路传感器上方的黑白纸，确认每一位的位置与极性。
3. 四路移至白底并保持约 60 ms，应有代码 1 的触发事件，恢复正常走线后三个采样周期应有恢复事件。四路同时覆盖黑线同理应触发代码 2。调试器可读取 <code>bt_tx_stats</code>，分别查看 TEL 丢弃、事件队列溢出、UART 错误和 DMA 失败帧数。
4. 在受控台架条件下验证轮速异常，保持有效走线和非零转速目标，模拟一路编码器无脉冲。该轮指令达到 25 后，持续 15 个可确认的采样区间应出现相应堵转告警。若输出继续达到上限且误差大于 10 pps，应出现该轮饱和告警。恢复脉冲后观察对应恢复事件。

### Keil / MDK 文件

在 App 分组手动添加 <code>App/bt_app.c</code>、<code>App/led_app.c</code> 和 <code>App/sys_app.c</code> 对应缺失的源文件。头文件通过现有 App include 路径引用。若工程仍是 DMA 配置前的版本，还需把本次 CubeMX 生成的 <code>Core/Src/dma.c</code> 加到 Application/User/Core，并确认 HAL 分组已包含 <code>Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c</code>。CMake 已包含这些源文件。

## ASCII 协议

一行一帧，格式为 <code>$正文*XX\r\n</code>。<code>XX</code> 是正文每个 ASCII 字节的 8 位 XOR，以两位大写十六进制书写。美元符号、星号和 CRLF 不参与校验。单帧最多 112 字节（含结尾）。

### TEL 依次发送的字段

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| ms | uint32 | STM32 自启动后的毫秒数，约 49.7 天回绕 |
| target_l | 1 位小数 | 左轮目标速度，pps |
| speed_l | 1 位小数 | 左轮滤波后的实测速度，pps |
| target_r | 1 位小数 | 右轮目标速度，pps |
| speed_r | 1 位小数 | 右轮滤波后的实测速度，pps |
| pwm_l | 1 位小数 | 左轮内环输出指令；遥控时为实际 PWM 幅值 |
| pwm_r | 1 位小数 | 右轮内环输出指令；遥控时为实际 PWM 幅值 |
| sensors | 4 个 0/1 | 顺序为 light[0] 到 light[3]，按设计从左到右，1 表示压黑线 |
| line_err | 有符号，2 位小数 | 偏线误差；全白/全黑时填 0.00，见位 0/1 |
| turn | 有符号，1 位小数 | 外环差速修正，pps；正值让左轮加速、右轮减速 |
| err_mask | 0xXX | 当前异常，位定义见下表 |

### ERR 字段与位表

<code>$ERR,ms,code,state,detail*XX\r\n</code>。<code>ms</code> 为确认事件的毫秒时刻。<code>code</code>、<code>state</code>、<code>detail</code> 都是十进制整数。<code>state=1</code> 为触发，<code>state=0</code> 为恢复。<code>detail</code> 的含义如下。

| 位 | 掩码 | ERR code | 条件 | detail |
| --- | --- | --- | --- | --- |
| 0 | 0x01 | 1 | 四路全白 | 0，异常时压线通道数 |
| 1 | 0x02 | 2 | 四路全黑／十字路口 | 4，异常时压线通道数 |
| 2 | 0x04 | 3 | 左轮目标 > 0，PWM ≥ 25，连续 15 个已施加驱动的采样区间无脉冲 | 1，左轮 |
| 3 | 0x08 | 4 | 右轮目标 > 0，PWM ≥ 25，连续 15 个已施加驱动的采样区间无脉冲 | 2，右轮 |
| 4 | 0x10 | 5 | 相邻采样序号跳变大于 1 | 触发为首次漏拍数，恢复为本次累计漏拍数 |
| 5 | 0x20 | 6 | 左轮连续 16 个采样达到 PWM 上限，目标比实测高出 10 pps 以上 | 1，左轮 |
| 6 | 0x40 | 7 | 右轮连续 16 个采样达到 PWM 上限，目标比实测高出 10 pps 以上 | 2，右轮 |
| 7 | 0x80 | — | 保留 | — |

全白和全黑的 TEL 位即时反映传感器状态，ERR 触发和恢复各需连续三次。轮速异常及采样丢拍的恢复也需连续三次满足恢复条件。单通道编码器无脉冲只能提示可能堵转、断线或动力不足，无法单独确定故障原因。

发送队列为 1024 字节，优先给事件预留空间，遥测放不下时整帧丢弃。异常触发/恢复先进入有限的事件队列，串口恢复之后继续发送。校验失败的帧不会进入曲线、告警或录制。
