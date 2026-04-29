# Robot_Myself — 代码总览

基于 STM32F407VG + FreeRTOS 的两轮自平衡机器人。使用 FOC 驱动无刷电机，AS5600 磁编码器测速，MPU6050 DMP 输出四元数计算俯仰角，TIM2 PWM 驱动四路舵机转向。

---

## 目录

- [硬件资源映射](#硬件资源映射)
- [FreeRTOS 任务](#freertos-任务)
- [FreeRTOS 队列](#freertos-队列)
- [函数总集](#函数总集)
- [数据结构](#数据结构)
- [串口命令协议](#串口命令协议)
- [系统启动时序](#系统启动时序)
- [关键常量](#关键常量)

---

## 硬件资源映射

| 外设 | 用途 |
|------|------|
| TIM2 CH1~CH4 | 四路舵机 PWM（50 Hz，1000~2000 µs） |
| TIM3 CH1~CH3 | 电机 M1 三相 FOC PWM |
| TIM4 CH1~CH3 | 电机 M2 三相 FOC PWM |
| I2C1 | AS5600 编码器 M1 |
| I2C2 | AS5600 编码器 M2 |
| I2C3 | MPU6050 IMU |
| USART2 + DMA1_Stream5 | 串口命令收发（115200 baud） |

---

## FreeRTOS 任务

| 任务名 | 句柄 | 优先级 | 栈 | 入口函数 | 功能 |
|--------|------|--------|----|---------|------|
| defaultTask | `defaultTaskHandle` | Normal | 512 B | `StartDefaultTask` | 空任务，仅 1 ms 延迟循环 |
| Read_Allead | `Read_AlleadHandle` | Low | 3072 B | `StartTask02` | UART DMA 轮询 + 命令解析 + 电机 FOC 步进主循环（1 ms） |
| Balance | `BalanceHandle` | Low | 1536 B | `StartTask03` | 平衡 PID 控制环（1 ms），仅 BAL 模式生效 |
| Run_By_Cmd | `Run_By_CmdHandle` | Low | 2048 B | `StartTask04` | 舵机初始化 + 阻塞等待 `Steering_Cmd` 队列执行转向 |

### 任务详情

**StartTask02 — Read_Allead**
- 调用 `Core_ControlInit()` 完成全部硬件初始化（编码器、FOC、MPU6050）
- 每轮循环：`PollUartSpeedCommandDma()` 处理串口命令 → `Core_MotorStep()` 执行 FOC
- 每 1000 ms 打印一次 `[RUN]` 运行状态日志

**StartTask03 — Balance**
- 每 1 ms 调用 `Core_BalanceStep1ms()`（仅当 `g_control_mode == CONTROL_MODE_BALANCE`）
- 包含跌倒保护：俯仰角超过 0.7 rad 时停止输出

**StartTask04 — Run_By_Cmd**
- 调用 `SteeringEngine_Init()` 启动 TIM2 PWM，初始角度对应 `steering 40`
- 阻塞等待 `Steering_CmdHandle` 队列，收到消息后调用 `SteeringEngine_SetSteeringPercent()`

---

## FreeRTOS 队列

| 队列名 | 句柄 | 深度 | 消息类型 | 用途 |
|--------|------|------|---------|------|
| Give_Data | `Give_DataHandle` | 16 | `uint16_t` | 串口命令解析后向 Task02 投递电机速度命令（当前实现直接写全局变量，队列保留备用） |
| Steering_Cmd | `Steering_CmdHandle` | 16 | `uint8_t` | 串口 `steering <N>` 命令投递给 Task04，值为 0~100 |

---

## 函数总集

### main.c

| 函数 | 说明 |
|------|------|
| `int main(void)` | 入口：初始化外设 → `MX_FREERTOS_Init()` → `osKernelStart()` |
| `void SystemClock_Config(void)` | 配置 PLL，系统主频 168 MHz（HSI 16 MHz × 168 / 8 / 2） |
| `void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)` | TIM1 溢出回调，调用 `HAL_IncTick()` 维护系统 Tick |
| `void Error_Handler(void)` | 关中断后死循环，供 HAL 错误回调使用 |

---

### freertos.c — 任务与命令解析

| 函数 | 说明 |
|------|------|
| `void MX_FREERTOS_Init(void)` | 创建两个消息队列和四个任务 |
| `void StartDefaultTask(void *argument)` | 空任务，1 ms 延迟 |
| `void StartTask02(void *argument)` | 主控循环：硬件初始化 + UART 轮询 + FOC 步进 |
| `void StartTask03(void *argument)` | 平衡 PID 控制循环，1 ms 周期 |
| `void StartTask04(void *argument)` | 舵机控制任务，阻塞等待队列消息 |
| `static bool ParsePercentCommand(const char *line, int *percent_value)` | 解析纯数字命令（0~100），用于 TEST 模式速度设定 |
| `static bool ParseDirectionCommand(const char *line, int8_t *dir_sign)` | 解析 `fwd` / `rev` 方向命令 |
| `static bool ParseDirectionSpeedCommand(const char *line, int8_t *dir_sign, int *percent_value)` | 解析 `fwd 50` / `rev 50` 格式（方向 + 速度百分比） |
| `static bool ParseSteeringCommand(const char *line, int *percent_value)` | 解析 `steering <0~100>` 转向命令 |
| `static bool ParsePitchOffsetCommand(const char *line, float *offset_rad)` | 解析 `PZ <float>` 俯仰零点偏移命令（弧度） |
| `static bool ParsePidCommand(const char *line, float *kp, float *ki, float *kd)` | 解析 `PID <kp> <ki> <kd>` 在线调参命令 |
| `static bool ParsePitchQueryCommand(const char *line)` | 解析 `PID?` / `P?` / `PSTAT` / `PIDSTAT` 查询命令 |
| `static bool ParseControlModeCommand(const char *line, ControlMode *mode)` | 解析 `BAL` / `TEST` 模式切换命令 |
| `static const char *Cmd_SkipSpaces(const char *p)` | 跳过字符串中的空格和 Tab |
| `static const char *Cmd_ExtractToken(const char *p, char *buf, uint32_t len)` | 从字符串中提取一个空格分隔的 token |
| `static void ProcessUartCommandByte(uint8_t ch)` | 将单个字节累积进命令行缓冲，遇 `\r` / `\n` 后执行解析 |
| `static bool PollUartSpeedCommandDma(void)` | 轮询 UART2 DMA 环形缓冲，逐字节送入命令处理器 |
| `void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)` | FreeRTOS 栈溢出钩子，记录任务名后死循环 |

---

### core.c — 控制核心

| 函数 | 说明 |
|------|------|
| `void Core_ControlInit(void)` | 初始化编码器、FOC 控制器、MPU6050，上电校准俯仰零点 |
| `void Core_ImuUpdate1ms(void)` | 排空 DMP FIFO 取最新四元数，计算并更新 `g_pitch_rad` |
| `void Core_BalanceStep1ms(void)` | 条件积分 PID 计算平衡转速，含跌倒保护和饱和防积分 |
| `void Core_ControlStep1ms(void)` | 组合调用：`Core_ImuUpdate1ms()` + `Core_BalanceStep1ms()` |
| `void Core_SetTargetSpeed(float rps)` | 设置 M1 目标转速（rev/s） |
| `void Core_SetTargetSpeed2(float rps)` | 设置 M2 目标转速（rev/s） |
| `float Core_GetTargetSpeed(void)` | 读取 M1 当前目标转速 |
| `float Core_GetMeasuredSpeed(void)` | 读取 M1 低通滤波后的实测转速（rev/s） |
| `float Core_GetMeasuredSpeed2(void)` | 读取 M2 实测转速（取反，适配机械安装方向） |
| `void Core_MotorStep(void)` | 检测换向触发制动，调用 `FOC_StartFOC()` 或 `FOC_Idle()` |
| `float Core_GetMotorUq(void)` | 获取 M1 扭矩电压幅值（sqrt(Uα²+Uβ²)） |
| `float Core_GetMotorUq2(void)` | 获取 M2 扭矩电压幅值 |
| `bool Core_GetMotorAngleValid(void)` | M1 编码器时间戳在 200 ms 内则有效（`ok1` 日志字段） |
| `bool Core_GetMotorAngleValid2(void)` | M2 编码器时间戳有效性检查 |
| `uint16_t Core_GetMotorRawAngle(void)` | M1 编码器原始角度值（0~4095，对应 0~360°） |
| `uint16_t Core_GetMotorRawAngle2(void)` | M2 编码器原始角度值 |
| `bool Core_GetMotorAssistActive(void)` | 电机辅助功能是否激活（当前固定返回 false） |
| `float Core_GetPitchRad(void)` | 读取当前俯仰角（弧度） |
| `float Core_GetPitchDeg(void)` | 读取当前俯仰角（度） |
| `void Core_SetPitchOffsetRad(float offset_rad)` | 设置俯仰零点偏移，同时清除 PID 积分 |
| `float Core_GetPitchOffsetRad(void)` | 读取俯仰零点偏移 |
| `void Core_SetBalancePid(float kp, float ki, float kd)` | 更新平衡 PID 参数，清除历史积分 |
| `void Core_GetBalancePid(float *kp, float *ki, float *kd)` | 读取当前平衡 PID 参数 |
| `void Core_ResetBalanceIntegrator(void)` | 强制清零 PID 积分项和上次误差 |
| `bool Core_IsImuReady(void)` | MPU6050 初始化是否完成 |
| `bool Core_IsImuSampleValid(void)` | 当前 IMU 数据是否有效（2 s 内有新数据） |
| `uint32_t Core_GetImuOkCount(void)` | IMU 成功读取帧计数 |
| `uint32_t Core_GetImuFailCount(void)` | IMU 失败读取帧计数 |
| `uint32_t Core_GetImuInitStage(void)` | MPU 初始化阶段号（100 = 完成，1x/2x = 各阶段失败） |
| `int32_t Core_GetImuInitLastRet(void)` | MPU 初始化最后一次错误返回码 |
| `static float Core_QuaternionToPitchRad(const long *quat)` | 四元数 → 俯仰角（弧度），asin(2(qw·qy − qz·qx)） |
| `static void Core_InitMpu(void)` | 完整 MPU6050 初始化流程（mpu_init → DMP 固件 → 方向 → FIFO 速率） |
| `static bool Core_ProbeMpuWhoAmI(uint8_t *whoami, uint8_t *detected_addr)` | 扫描 0x68/0x69 两个地址探测 MPU6050 |
| `static bool Core_AutoZeroPitchAtBoot(void)` | 上电采集 80 帧 IMU 数据，均值作为俯仰零点 |
| `static float Core_Clamp(float value, float min, float max)` | 将值夹限在 [min, max] 内 |
| `static float Core_NormalizeAngle(float angle)` | 归一化角度到 (−π, π] |
| `static uint16_t Core_OrientationMatrixToScalar(const int8_t mtx[9])` | 3×3 方向矩阵转换为 DMP 方向标量 |
| `static uint16_t Core_RowToScale(const int8_t row[3])` | 单行向量编码为 3-bit 方向值（供上一函数使用） |

---

### foc.c — 磁场定向控制

| 函数 | 说明 |
|------|------|
| `void FOC_Init(FOC_t *foc, ...)` | 初始化 FOC 实例：绑定 PWM 定时器/通道、编码器，设置 12 V / 7 极对数，初始化速度 PID 和低通滤波器 |
| `void FOC_StartPwm(FOC_t *foc)` | 启动三相 PWM 输出（HAL_TIM_PWM_Start × 3） |
| `void FOC_SetPwm(FOC_t *foc, float Ua, float Ub, float Uc)` | 将三相电压（V）归一化为占空比后写入定时器比较寄存器 |
| `void FOC_SetZeroElectricAngle(FOC_t *foc, float angle)` | 手动设置电角度零点（一般由 `FOC_AlignSensor` 自动标定） |
| `void FOC_AlignSensor(FOC_t *foc, uint8_t pole_pairs, int8_t encoder_dir)` | 施加 d 轴电压 2 s 让转子对齐，读取编码器值标定电角度零点 |
| `void FOC_StartFOC(FOC_t *foc, float target_speed)` | 主控制函数：读编码器 → 滤波速度 → PID 计算 Uq → 施加扭矩；编码器读取失败时自动清零扭矩防止抱死 |
| `void FOC_Idle(FOC_t *foc)` | 三相等占空比输出（零扭矩），电机自由惰转，同时清 PID 积分 |
| `static float FOC_NormalizeAngle(float angle)` | 归一化角度到 [0, 2π) |
| `static float FOC_ElectricalAngle(FOC_t *foc)` | 由机械角度 × 极对数 − 零点偏移 得到电角度 |
| `static void FOC_SetTorque(FOC_t *foc, float Uq, float angle_el)` | Park/Clarke 逆变换：Uq + 电角度 → Uα、Uβ → Ua、Ub、Uc → PWM |

---

### as5600.c — 磁编码器驱动

| 函数 | 说明 |
|------|------|
| `void AS5600_Init(AS5600_t *as5600, I2C_HandleTypeDef *hi2c)` | 初始化编码器结构体，读取初始角度作为基准 |
| `float AS5600_ReadAngle(AS5600_t *as5600)` | 读取机械角度（°，0~360），I2C 失败返回 −1 |
| `float AS5600_GetRadians(AS5600_t *as5600)` | 读取机械角度（rad，0~2π），I2C 失败返回 −1 |
| `bool AS5600_SensorUpdate(AS5600_t *as5600)` | 读取最新角度，更新圈数和时间戳；I2C 失败返回 false，不修改状态 |
| `float AS5600_GetAngle(AS5600_t *as5600)` | 返回累计角度（rad，包含完整圈数） |
| `float AS5600_GetVelocity(AS5600_t *as5600)` | 由角度差/时间差计算角速度（rad/s） |
| `float AS5600_GetMechanicalAngle(AS5600_t *as5600)` | 返回上次读取的单圈机械角度（rad） |
| `float AS5600_GetFilteredVelocity(AS5600_t *as5600, LowPassFilter *filter)` | 计算角速度后经低通滤波返回 |
| `static uint8_t AS5600_ReadRegs(AS5600_t *as5600, uint8_t reg, uint8_t *buf, uint8_t len)` | I2C 读寄存器；失败时自动 DeInit/Init 恢复总线 |

---

### pid.c — PID 控制器

| 函数 | 说明 |
|------|------|
| `void PID_Init(PID_t *pid, float kp, float ki, float kd, float integral_limit)` | 初始化 PID 参数和积分限幅，清零历史状态 |
| `float PID_Compute(PID_t *pid, float target, float current, float dt)` | 计算 PID 输出：P + 条件积分 I（限幅） + D（差分） |

---

### lowpass_filter.c — 一阶低通滤波器

| 函数 | 说明 |
|------|------|
| `void LowPassFilter_Init(LowPassFilter *filter, float time_constant)` | 初始化滤波器时间常数 Tf（秒） |
| `float LowPassFilter_Update(LowPassFilter *filter, float x)` | 更新滤波输出：α = Tf/(Tf+dt)，y = α·y_prev + (1−α)·x；dt > 0.3 s 时直通不滤波 |

---

### steering_engine.c — 舵机转向控制

| 函数 | 说明 |
|------|------|
| `void SteeringEngine_Init(void)` | 启动 TIM2 四通道 PWM，以 `steering 40` 对应角度作为初始位置 |
| `bool SteeringEngine_SetPercent(SteeringServoId servo_id, uint8_t percent)` | 设置单个舵机占空比（0~100%），写入 TIM2 比较寄存器 |
| `bool SteeringEngine_SetSteeringPercent(uint8_t percent)` | 四舵机联动转向：LF=RB=percent，LB=RF=100−percent |
| `uint8_t SteeringEngine_GetPercent(SteeringServoId servo_id)` | 读取指定舵机的当前百分比 |
| `static uint32_t SteeringPercentToPulse(uint8_t percent)` | 百分比 → 脉宽（µs），线性映射 1000~2000 µs |

---

### 外设初始化（HAL 生成）

| 函数 | 文件 | 说明 |
|------|------|------|
| `void MX_GPIO_Init(void)` | gpio.c | 初始化 GPIO 时钟 |
| `void MX_DMA_Init(void)` | dma.c | 使能 DMA1_Stream5 中断（USART2 RX） |
| `void MX_I2C1_Init(void)` | i2c.c | I2C1，100 kHz，接 M1 编码器 |
| `void MX_I2C2_Init(void)` | i2c.c | I2C2，100 kHz，接 M2 编码器 |
| `void MX_I2C3_Init(void)` | i2c.c | I2C3，100 kHz，接 MPU6050 |
| `void MX_TIM2_Init(void)` | tim.c | TIM2，50 Hz，Period=19999，驱动四路舵机 |
| `void MX_TIM3_Init(void)` | tim.c | TIM3，168 kHz，Period=999，M1 FOC PWM |
| `void MX_TIM4_Init(void)` | tim.c | TIM4，168 kHz，Period=999，M2 FOC PWM |
| `void MX_USART2_UART_Init(void)` | usart.c | USART2，115200 baud，8N1，开启 RX DMA |

---

### 中断处理

| 函数 | 文件 | 说明 |
|------|------|------|
| `void NMI_Handler(void)` | stm32f4xx_it.c | 不可屏蔽中断，死循环 |
| `void HardFault_Handler(void)` | stm32f4xx_it.c | 捕获 CFSR/HFSR/BFAR/MMAR 后死循环，方便调试 |
| `void DMA1_Stream5_IRQHandler(void)` | stm32f4xx_it.c | USART2 RX DMA 中断，转交 HAL 处理 |
| `void TIM1_UP_TIM10_IRQHandler(void)` | stm32f4xx_it.c | TIM1 更新中断，转交 HAL 处理（维护系统 Tick） |

---

## 数据结构

### FOC_t（foc.h）

```c
typedef struct {
    float  voltage_power_supply;  // 电源电压，默认 12 V
    uint8_t pole_pairs;           // 极对数，默认 7
    float  zero_electric_angle;   // 电角度零点（对齐标定）
    int8_t encoder_dir;           // 编码器方向 ±1

    TIM_HandleTypeDef *A_htim;  uint16_t A_channel;
    TIM_HandleTypeDef *B_htim;  uint16_t B_channel;
    TIM_HandleTypeDef *C_htim;  uint16_t C_channel;

    PID_t          pid;           // 速度 PID（Kp=0.2, Ki=0.1, Kd=0）
    LowPassFilter  speed_lpf;     // 速度低通滤波（Tf=0.01 s）
    AS5600_t      *encoder;

    float shaft_angle;
    float Ualpha, Ubeta;          // Clarke 变换中间量
    float Ua, Ub, Uc;             // 三相电压
    float dc_a, dc_b, dc_c;      // PWM 占空比 0~1
} FOC_t;
```

### AS5600_t（as5600.h）

```c
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint32_t angle_prev_ts;       // 上次成功读取时间戳（ms）
    float    angle_prev;          // 上次机械角度（rad）
    float    full_rotations;      // 累计完整圈数
    float    vel_angle_prev;      // 速度计算基准角度
    float    vel_full_rotations;  // 速度计算基准圈数
    float    vel_angle_prev_ts;   // 速度计算基准时间戳
} AS5600_t;
```

### PID_t（pid.h）

```c
typedef struct {
    float kp, ki, kd;
    float integral_limit;  // 积分饱和限幅
    float integral;        // 当前积分值
    float prev_error;      // 上一次误差
} PID_t;
```

### LowPassFilter（lowpass_filter.h）

```c
typedef struct {
    float    Tf;               // 时间常数（s）
    uint32_t timestamp_prev;   // 上次更新时间（ms）
    float    y_prev;           // 上次输出值
} LowPassFilter;
```

### SteeringServoId（steering_engine.h）

```c
typedef enum {
    STEERING_SERVO_LF = 0,  // 左前
    STEERING_SERVO_RF,      // 右前
    STEERING_SERVO_LB,      // 左后
    STEERING_SERVO_RB,      // 右后
    STEERING_SERVO_COUNT
} SteeringServoId;
```

---

## 串口命令协议

波特率 115200，命令以 `\r` 或 `\n` 结尾，缓冲区 16 字节。

| 命令格式 | 示例 | 说明 |
|---------|------|------|
| `BAL` | `BAL` | 切换到平衡控制模式 |
| `TEST` | `TEST` | 切换到电机测试模式 |
| `0~100` | `60` | TEST 模式下设置电机速度百分比 |
| `fwd` / `rev` | `fwd` | 设置电机正转/反转方向 |
| `fwd <0~100>` / `rev <0~100>` | `fwd 50` | 方向 + 速度一并设置 |
| `steering <0~100>` | `steering 40` | 设置转向角度百分比 |
| `PZ <float>` | `PZ 0.05` | 设置俯仰零点偏移（弧度） |
| `PID <kp> <ki> <kd>` | `PID 60 0 2.0` | 在线调整平衡 PID 参数 |
| `PID?` / `PIDSTAT` | `PID?` | 查询当前 PID 参数和俯仰角 |

### 运行日志格式

```
[RUN] m=BAL cmd=0 t1=5000 s1=-4200 s2=-4100 ok1=1 raw1=1800 uq1=5000 ok2=1 raw2=2100 uq2=5000 p=-8.32
```

| 字段 | 说明 |
|------|------|
| `m` | 当前模式（BAL / TEST） |
| `cmd` | 速度命令（×1000 rev/s） |
| `t1` | M1 目标速度（mrad/s） |
| `s1` / `s2` | M1/M2 实测速度（mrad/s） |
| `ok1` / `ok2` | 编码器时间戳有效（1=200 ms 内有新数据） |
| `raw1` / `raw2` | 编码器原始角度（0~4095） |
| `uq1` / `uq2` | 扭矩电压幅值（mV） |
| `p` | 俯仰角（°） |

---

## 系统启动时序

```
main()
 ├─ HAL_Init / SystemClock_Config
 ├─ MX_GPIO/DMA/I2C/TIM/USART_Init
 ├─ MX_FREERTOS_Init
 │   ├─ osMessageQueueNew  → Give_Data, Steering_Cmd
 │   └─ osThreadNew        → Task01~04
 └─ osKernelStart()
     ├─ Task02 (Read_Allead) 首次运行
     │   └─ Core_ControlInit()
     │       ├─ AS5600_Init ×2 (I2C1, I2C2)
     │       ├─ FOC_Init ×2
     │       ├─ FOC_StartPwm ×2
     │       ├─ FOC_AlignSensor ×2  ← 各占 2 s，转子对齐
     │       ├─ Core_InitMpu()      ← 加载 DMP 固件
     │       └─ Core_AutoZeroPitchAtBoot()  ← 采 80 帧校准零点
     ├─ Task03 (Balance)  → 1 ms 平衡 PID 循环
     └─ Task04 (Run_By_Cmd) → SteeringEngine_Init，阻塞等待队列
```

---

## 关键常量

| 常量 | 值 | 说明 |
|------|----|------|
| `CORE_BALANCE_KP_DEFAULT` | 60.0 | 平衡 P 系数默认值 |
| `CORE_BALANCE_KI_DEFAULT` | 0.0 | 平衡 I 系数默认值 |
| `CORE_BALANCE_KD_DEFAULT` | 0.8 | 平衡 D 系数默认值 |
| `CORE_BALANCE_MAX_RPS` | 8.0 | 平衡输出最大转速（rev/s） |
| `CORE_BALANCE_INTEGRAL_LIMIT` | 3.0 | PID 积分限幅 |
| `CORE_BALANCE_FALL_ANGLE_RAD` | 0.7 | 跌倒保护角度阈值（≈40°） |
| `CORE_MOTOR_BRAKE_MS_MAX` | 20 | 换向制动最长时间（ms） |
| `CORE_MOTOR_BRAKE_THRESHOLD` | 1.0 | 触发换向制动的最低速度（rad/s） |
| `CORE_DMP_FIFO_RATE_HZ` | 100 | DMP 输出帧率（Hz） |
| `BLDC_CMD_MAX_ABS_RPS` | 8.0 | 串口命令最大速度（rev/s） |
| `SERVO_PULSE_MIN_US` | 1000 | 舵机最小脉宽（µs） |
| `SERVO_PULSE_MAX_US` | 2000 | 舵机最大脉宽（µs） |
