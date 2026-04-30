# Robot_Myself — 两轮自平衡机器人

基于 STM32F407VG + FreeRTOS 的两轮自平衡机器人，采用 FOC（磁场定向控制）驱动无刷电机，MPU6050 DMP 提供四元数姿态，AS5600 磁编码器测速，四路舵机实现转向。

---

## 硬件配置

| 组件 | 型号 / 参数 |
|------|------------|
| MCU | STM32F407VG，168 MHz，1 MB Flash，192 KB RAM |
| 电机 | 双无刷电机，7 极对数，TIM3 / TIM4 PWM 驱动 |
| 编码器 | 双 AS5600 磁编码器，I2C1 / I2C2 |
| IMU | MPU6050，I2C3，DMP 固件输出四元数 |
| 舵机 | 四路舵机，TIM2 PWM，50 Hz，1000–2000 µs |
| 通信 | USART2，115200 baud，DMA 接收 |

---

## 软件架构

```
UART 输入 (115200 baud)
    │
    ▼
Task02 (Read_Allead)：解析命令 → Give_Data 队列
    │                              │
    │                              ▼
    │                    Task03 (Balance)：平衡 PID → 电机目标转速
    │
    ▼
Task02：Core_MotorStep() → FOC_StartFOC() → PWM 输出

UART 转向命令 → Steering_Cmd 队列 → Task04 (Run_By_Cmd) → 舵机 PWM
```

控制结构为**级联 PID**：
- 外环：速度环（目标速度 → 俯仰角偏置）
- 内环：平衡环（俯仰角误差 → 电机力矩）

---

## FreeRTOS 任务

### `defaultTask` — 空闲任务
- **入口函数**：`StartDefaultTask`
- **优先级**：Normal
- **栈大小**：512 B
- **作用**：系统空闲任务，每 1 ms 延时一次，无实际业务逻辑。

---

### `Read_Allead` — 主控制循环
- **入口函数**：`StartTask02`
- **优先级**：Low
- **栈大小**：3072 B
- **作用**：
  1. 首次运行时调用 `Core_ControlInit()` 初始化所有硬件（编码器、FOC、MPU6050）。
  2. 每 1 ms 调用 `PollUartSpeedCommandDma()` 轮询 UART2 DMA 缓冲区，解析命令并写入队列。
  3. 每 1 ms 调用 `Core_MotorStep()` 执行 FOC 步进，驱动双电机。
  4. 每 20 ms 通过 UART 打印 `[RUN]` 状态日志（俯仰角、转速、PID 输出等）。

---

### `Balance` — 平衡控制
- **入口函数**：`StartTask03`
- **优先级**：Low
- **栈大小**：1536 B
- **作用**：
  1. 仅在 `g_control_mode == CONTROL_MODE_BALANCE` 时激活。
  2. 每 1 ms 调用 `Core_BalanceStep1ms()`，执行级联 PID：速度外环输出俯仰角目标，俯仰角内环输出电机转速指令。
  3. 跌倒保护：俯仰角超过 ±0.7 rad（约 ±40°）时立即停止输出。

---

### `Run_By_Cmd` — 舵机转向控制
- **入口函数**：`StartTask04`
- **优先级**：Low
- **栈大小**：2048 B
- **作用**：
  1. 初始化时调用 `SteeringEngine_Init()` 配置四路舵机 PWM。
  2. 阻塞等待 `Steering_Cmd` 队列（超时 10 ms）。
  3. 收到消息后调用 `SteeringEngine_SetSteeringPercent()` 同步设置四路舵机角度。

---

## FreeRTOS 队列

### `Give_Data`
- **句柄**：`Give_DataHandle`
- **深度**：16 条
- **消息类型**：`uint16_t`（实际为 `int16_t × 100` 编码的速度百分比）
- **数据流向**：Task02（UART 命令解析）→ Task02（`Core_SetSpeedTarget`）
- **作用**：将 UART 解析出的速度指令（0–100%）传递给电机控制逻辑，解耦命令接收与执行。

### `Steering_Cmd`
- **句柄**：`Steering_CmdHandle`
- **深度**：16 条
- **消息类型**：`uint8_t`（0–100%）
- **数据流向**：Task02（UART 命令解析）→ Task04（舵机执行）
- **作用**：将 UART 解析出的转向指令传递给舵机控制任务，实现异步转向控制。

---

## 函数说明

### `core.c` / `core.h` — 控制核心

#### 初始化
| 函数 | 说明 |
|------|------|
| `Core_ControlInit()` | 初始化双编码器、双 FOC 控制器、MPU6050，执行开机俯仰角自动校零 |
| `Core_InitMpu()` | 初始化 MPU6050 DMP 固件，配置 100 Hz 输出速率和方向矩阵 |
| `Core_AutoZeroPitchAtBoot()` | 开机静止时采集 50 次 IMU 数据，自动设置俯仰角零点 |
| `Core_ProbeMpuWhoAmI(whoami, addr)` | 探测 MPU6050 I2C 地址（0x68 / 0x69），返回 WHO_AM_I 寄存器值 |

#### IMU 与俯仰角
| 函数 | 说明 |
|------|------|
| `Core_ImuUpdate1ms()` | 读取 DMP FIFO，将四元数转换为俯仰角，更新 `g_pitch_rad` |
| `Core_QuaternionToPitchRad(quat)` | 将 DMP 输出的 32 位定点四元数转换为俯仰角（弧度） |
| `Core_GetPitchRad()` | 获取当前俯仰角（弧度） |
| `Core_GetPitchDeg()` | 获取当前俯仰角（度） |
| `Core_SetPitchOffsetRad(offset)` | 设置俯仰角零点偏置（弧度） |
| `Core_GetPitchOffsetRad()` | 读取当前俯仰角零点偏置 |

#### 平衡控制
| 函数 | 说明 |
|------|------|
| `Core_BalanceStep1ms()` | 1 ms 平衡 PID 主循环：速度外环 → 俯仰角内环 → 电机转速输出，含跌倒保护 |
| `Core_SetBalancePid(kp, ki, kd)` | 设置平衡内环 PID 参数 |
| `Core_GetBalancePid(kp, ki, kd)` | 读取平衡内环 PID 参数 |
| `Core_ResetBalanceIntegrator()` | 清除平衡 PID 积分项 |

#### 速度控制
| 函数 | 说明 |
|------|------|
| `Core_SetSpeedTarget(rps)` | 设置速度外环目标（转/秒） |
| `Core_GetSpeedTarget()` | 读取速度外环目标 |
| `Core_SetSpeedPid(kp, ki, kd)` | 设置速度外环 PID 参数 |
| `Core_GetSpeedPid(kp, ki, kd)` | 读取速度外环 PID 参数 |
| `Core_ResetSpeedIntegrator()` | 清除速度 PID 积分项 |

#### 电机控制
| 函数 | 说明 |
|------|------|
| `Core_SetTargetSpeed(rps)` | 设置电机 1 目标转速（转/秒） |
| `Core_SetTargetSpeed2(rps)` | 设置电机 2 目标转速 |
| `Core_GetTargetSpeed()` | 读取电机 1 目标转速 |
| `Core_GetMeasuredSpeed()` | 读取电机 1 实测转速（转/秒） |
| `Core_GetMeasuredSpeed2()` | 读取电机 2 实测转速 |
| `Core_MotorStep()` | 执行双电机 FOC 步进（每 1 ms 调用一次） |
| `Core_GetMotorUq()` | 读取电机 1 力矩电压幅值 Uq |
| `Core_GetMotorUq2()` | 读取电机 2 力矩电压幅值 Uq |
| `Core_GetMotorAngleValid()` | 检查电机 1 编码器是否有效（200 ms 超时） |
| `Core_GetMotorAngleValid2()` | 检查电机 2 编码器是否有效 |
| `Core_GetMotorRawAngle()` | 读取电机 1 原始角度（0–4095） |
| `Core_GetMotorRawAngle2()` | 读取电机 2 原始角度 |

#### IMU 状态
| 函数 | 说明 |
|------|------|
| `Core_IsImuReady()` | MPU6050 是否初始化完成 |
| `Core_IsImuSampleValid()` | 当前 IMU 采样是否有效 |
| `Core_GetImuOkCount()` | 累计成功读取 IMU 次数 |
| `Core_GetImuFailCount()` | 累计失败读取 IMU 次数 |
| `Core_GetImuInitStage()` | MPU 初始化阶段（100 = 完成，1x/2x = 错误码） |
| `Core_GetImuInitLastRet()` | 最近一次 MPU 初始化错误码 |

---

### `foc.c` / `foc.h` — 磁场定向控制（FOC）

| 函数 | 说明 |
|------|------|
| `FOC_Init(foc, ...)` | 初始化 FOC 实例，绑定 TIM、编码器、极对数、方向等参数 |
| `FOC_StartPwm(foc)` | 启动三相 PWM 输出 |
| `FOC_SetPwm(foc, Ua, Ub, Uc)` | 直接设置三相电压（用于对齐和调试） |
| `FOC_SetZeroElectricAngle(foc, angle)` | 设置电气角零点（编码器对齐后调用） |
| `FOC_AlignSensor(foc, pole_pairs, dir)` | 开机传感器对齐：施加固定电压 2 s，记录电气角零点 |
| `FOC_StartFOC(foc, target_speed)` | FOC 主控制循环：读编码器 → 计算电气角 → Park/Clarke 逆变换 → 输出 PWM |
| `FOC_Idle(foc)` | 设置零力矩，电机自由旋转 |
| `FOC_SetTorque(foc, Uq, angle_el)` | Park/Clarke 逆变换，将 Uq 转换为三相电压并输出 |
| `FOC_ElectricalAngle(foc)` | 由编码器机械角计算当前电气角 |
| `FOC_NormalizeAngle(angle)` | 将角度归一化到 [0, 2π) |

---

### `as5600.c` / `as5600.h` — AS5600 磁编码器驱动

| 函数 | 说明 |
|------|------|
| `AS5600_Init(as5600, hi2c)` | 初始化编码器实例，绑定 I2C 句柄 |
| `AS5600_ReadAngle(as5600)` | 读取当前角度（度，0–360） |
| `AS5600_GetRadians(as5600)` | 读取当前角度（弧度，0–2π） |
| `AS5600_SensorUpdate(as5600)` | 更新角度和累计圈数（需周期性调用） |
| `AS5600_GetAngle(as5600)` | 获取含圈数的累计角度（弧度） |
| `AS5600_GetVelocity(as5600)` | 计算角速度（rad/s） |
| `AS5600_GetMechanicalAngle(as5600)` | 获取单圈机械角（弧度） |
| `AS5600_GetFilteredVelocity(as5600, filter)` | 获取低通滤波后的角速度 |
| `AS5600_ReadRegs(as5600, reg, buf, len)` | I2C 寄存器读取，含总线错误自动恢复 |

---

### `pid.c` / `pid.h` — PID 控制器

| 函数 | 说明 |
|------|------|
| `PID_Init(pid, kp, ki, kd, integral_limit)` | 初始化 PID 实例，设置增益和积分限幅 |
| `PID_Compute(pid, target, current, dt)` | 计算 PID 输出，含积分限幅和微分项 |

---

### `lowpass_filter.c` / `lowpass_filter.h` — 一阶低通滤波器

| 函数 | 说明 |
|------|------|
| `LowPassFilter_Init(filter, time_constant)` | 初始化滤波器，设置时间常数 τ |
| `LowPassFilter_Update(filter, x)` | 更新滤波器，返回滤波后的值：`y = y_prev + (x - y_prev) * dt / (τ + dt)` |

---

### `steering_engine.c` / `steering_engine.h` — 舵机转向控制

| 函数 | 说明 |
|------|------|
| `SteeringEngine_Init()` | 初始化四路舵机，启动 TIM2 PWM，设置初始位置为 50% |
| `SteeringEngine_SetPercent(servo_id, percent)` | 设置指定舵机位置（0–100%，对应 1000–2000 µs） |
| `SteeringEngine_SetSteeringPercent(percent)` | 同步设置四路舵机（左右镜像），用于整体转向 |
| `SteeringEngine_GetPercent(servo_id)` | 读取指定舵机当前位置百分比 |
| `SteeringPercentToPulse(percent)` | 将百分比转换为 TIM2 比较值（脉宽 µs） |

---

### `freertos.c` — 任务与命令解析

| 函数 | 说明 |
|------|------|
| `MX_FREERTOS_Init()` | 创建两个消息队列和四个 FreeRTOS 任务 |
| `ProcessUartCommandByte(ch)` | 逐字节累积 UART 输入，遇到换行符触发命令解析 |
| `PollUartSpeedCommandDma()` | 轮询 UART2 DMA 环形缓冲区，提取新字节并调用 `ProcessUartCommandByte` |
| `ParsePercentCommand(line, percent)` | 解析纯数字百分比命令（如 `50`） |
| `ParseDirectionCommand(line, dir)` | 解析方向命令（`fwd` / `rev`） |
| `ParseDirectionSpeedCommand(line, dir, percent)` | 解析方向+速度命令（如 `fwd 50`） |
| `ParseSteeringCommand(line, percent)` | 解析转向命令（如 `steering 50`） |
| `ParsePitchOffsetCommand(line, offset)` | 解析俯仰角偏置命令（如 `PZ 0.05`） |
| `ParsePidCommand(line, kp, ki, kd)` | 解析 PID 参数命令（如 `PID 310 0 5000`） |
| `ParsePitchQueryCommand(line)` | 解析查询命令（`PID?` / `P?`） |
| `ParseControlModeCommand(line, mode)` | 解析控制模式命令（`BAL` / `TEST`） |
| `Cmd_SkipSpaces(p)` | 跳过字符串中的空白字符 |
| `Cmd_ExtractToken(p, buf, len)` | 从字符串中提取一个 token |
| `vApplicationStackOverflowHook(task, name)` | FreeRTOS 栈溢出钩子，触发时进入死循环 |

---

## UART 命令接口

通过 USART2（115200 baud）发送以下命令（以 `\n` 结尾）：

| 命令示例 | 说明 |
|---------|------|
| `fwd 50` | 前进，速度 50% |
| `rev 30` | 后退，速度 30% |
| `0` | 停止 |
| `steering 70` | 转向，70%（四路舵机同步） |
| `BAL` | 切换到平衡模式 |
| `TEST` | 切换到电机测试模式 |
| `PID 310 0 5000` | 设置平衡 PID 参数（Kp Ki Kd） |
| `PID?` | 查询当前 PID 参数和俯仰角 |
| `PZ 0.05` | 设置俯仰角零点偏置（弧度） |

---

## 关键控制参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `CORE_BALANCE_KP_DEFAULT` | 310.0 | 平衡内环比例增益 |
| `CORE_BALANCE_KI_DEFAULT` | 0.0 | 平衡内环积分增益 |
| `CORE_BALANCE_KD_DEFAULT` | 5000.0 | 平衡内环微分增益 |
| `CORE_BALANCE_MAX_RPS` | 8.0 | 电机最大输出转速（转/秒） |
| `CORE_BALANCE_INTEGRAL_LIMIT` | 3.0 | PID 积分限幅 |
| `CORE_BALANCE_FALL_ANGLE_RAD` | 0.7 | 跌倒保护阈值（约 ±40°） |
| `CORE_BALANCE_TARGET_PITCH_RAD` | -0.04712 | 目标俯仰角（约 -2.5°） |
| `CORE_DMP_FIFO_RATE_HZ` | 100 | IMU 输出频率（Hz） |
| `BLDC_CMD_MAX_ABS_RPS` | 8.0 | UART 速度命令最大值 |

---

## 目录结构

```
Robot_Myself-main/
├── Core/
│   ├── Inc/
│   │   ├── core.h              # 控制核心 API
│   │   ├── foc.h               # FOC 电机控制
│   │   ├── as5600.h            # AS5600 编码器驱动
│   │   ├── pid.h               # PID 控制器
│   │   ├── lowpass_filter.h    # 低通滤波器
│   │   ├── steering_engine.h   # 舵机控制
│   │   ├── inv_mpu.h           # MPU6050 驱动
│   │   └── FreeRTOSConfig.h    # FreeRTOS 配置
│   └── Src/
│       ├── main.c              # 入口，时钟配置
│       ├── freertos.c          # 任务创建，UART 命令解析
│       ├── core.c              # 控制核心（平衡、IMU、电机管理）
│       ├── foc.c               # FOC 实现（Park/Clarke 变换）
│       ├── as5600.c            # 磁编码器 I2C 驱动
│       ├── pid.c               # PID 控制器
│       ├── lowpass_filter.c    # 一阶低通滤波器
│       ├── steering_engine.c   # 四路舵机 PWM 控制
│       └── inv_mpu.c           # MPU6050 + DMP 驱动
└── README.md
```
