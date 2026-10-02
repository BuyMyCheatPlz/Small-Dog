#include "core.h"

#include "foc.h"
#include "as5600.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CORE_PI                         (3.14159265358979323846f)
#define CORE_TWO_PI                     (6.28318530717958647692f)
#define CORE_DT_S                       (0.001f)
#define CORE_BALANCE_TARGET_PITCH_RAD    (-0.04537f)  /* -2.50 deg, measured at balance point */
#define CORE_BALANCE_KP_DEFAULT         (35.0f)
#define CORE_BALANCE_KI_DEFAULT         (0.0f)
#define CORE_BALANCE_KD_DEFAULT         (2.0f)
#define CORE_BALANCE_MAX_RPS             (12.0f)
#define CORE_BALANCE_INTEGRAL_LIMIT      (3.0f)
/* 超过此角度视为已跌倒无法恢复，停止输出 */
#define CORE_BALANCE_FALL_ANGLE_RAD      (0.7f)
#define CORE_DMP_FIFO_RATE_HZ           (100U)
#define CORE_DMP_FEATURES               (DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_GYRO_CAL)
/* 陀螺仪采样率：1kHz（与 1ms 控制周期对齐），DLPF 42Hz 滤除电机振动 */
#define CORE_MPU_SAMPLE_RATE_HZ         (1000U)
#define CORE_MPU_DLPF_HZ                (42U)
#define CORE_BOOT_PITCH_ZERO_SAMPLES    (80U)
#define CORE_BOOT_PITCH_ZERO_TIMEOUT_MS (1500U)

/* 速度环参数 */
#define CORE_SPEED_KP_DEFAULT           (0.0000001f)
#define CORE_SPEED_KI_DEFAULT           (0.0f)
#define CORE_SPEED_KD_DEFAULT           (0.0f)
/* 速度环积分限幅（单位：rad，即俯仰角偏置限制） */
#define CORE_SPEED_INTEGRAL_LIMIT       (0.1f)
/* 速度环对平衡目标角度的最大修正量（rad） */
#define CORE_SPEED_MAX_PITCH_BIAS_RAD   (0.15f)

static float g_pitch_rad = 0.0f;
static float g_pitch_deg = 0.0f;
static float g_pitch_offset_rad = 0.0f;
static float g_pitch_integral = 0.0f;
static float g_pitch_prev_error = 0.0f;
static float g_pitch_rate_rad_s = 0.0f;
static float g_pitch_prev_sample_rad = 0.0f;
static uint32_t g_imu_prev_tick = 0U;
static float g_balance_kp = CORE_BALANCE_KP_DEFAULT;
static float g_balance_ki = CORE_BALANCE_KI_DEFAULT;
static float g_balance_kd = CORE_BALANCE_KD_DEFAULT;

/* 速度环状态 */
static float g_speed_target_rps = 0.0f;
static float g_speed_integral = 0.0f;
static float g_speed_prev_error = 0.0f;
static float g_speed_kp = CORE_SPEED_KP_DEFAULT;
static float g_speed_ki = CORE_SPEED_KI_DEFAULT;
static float g_speed_kd = CORE_SPEED_KD_DEFAULT;

static bool g_core_inited = false;
static bool g_mpu_ready = false;
static bool g_imu_sample_valid = false;
static uint32_t g_imu_ok_count = 0U;
static uint32_t g_imu_fail_count = 0U;
static uint32_t g_imu_stale_ms = 0U;
static uint32_t g_imu_init_stage = 0U;
static int32_t g_imu_init_last_ret = 0;

/* FOC motor instances */
static FOC_t g_foc1;
static FOC_t g_foc2;
static AS5600_t g_encoder1;
static AS5600_t g_encoder2;
static float g_motor1_target_rps = 0.0f;
static float g_motor2_target_rps = 0.0f;

static float Core_QuaternionToPitchRad(const long *quat);

static bool Core_ProbeMpuWhoAmI(uint8_t *whoami, uint8_t *detected_addr)
{
  static const uint8_t candidate_addrs[] = {0x68U, 0x69U};
  uint32_t i;

  if ((whoami == NULL) || (detected_addr == NULL))
  {
    return false;
  }

  for (i = 0U; i < (sizeof(candidate_addrs) / sizeof(candidate_addrs[0])); i++)
  {
    uint16_t addr = (uint16_t)(candidate_addrs[i] << 1);
    if ((HAL_I2C_IsDeviceReady(&hi2c3, addr, 3U, 20U) == HAL_OK) &&
        (HAL_I2C_Mem_Read(&hi2c3, addr, 0x75U, I2C_MEMADD_SIZE_8BIT, whoami, 1U, 30U) == HAL_OK))
    {
      *detected_addr = candidate_addrs[i];
      return true;
    }
  }

  return false;
}

static uint16_t Core_RowToScale(const int8_t row[3])
{
  if (row[0] > 0)
  {
    return 0U;
  }
  if (row[0] < 0)
  {
    return 4U;
  }
  if (row[1] > 0)
  {
    return 1U;
  }
  if (row[1] < 0)
  {
    return 5U;
  }
  if (row[2] > 0)
  {
    return 2U;
  }
  if (row[2] < 0)
  {
    return 6U;
  }
  return 7U;
}

static uint16_t Core_OrientationMatrixToScalar(const int8_t mtx[9])
{
  uint16_t scalar;

  scalar = Core_RowToScale(&mtx[0]);
  scalar |= (uint16_t)(Core_RowToScale(&mtx[3]) << 3);
  scalar |= (uint16_t)(Core_RowToScale(&mtx[6]) << 6);

  return scalar;
}

static bool Core_AutoZeroPitchAtBoot(void)
{
  short gyro[3] = {0};
  short accel[3] = {0};
  long quat[4] = {0};
  unsigned long timestamp = 0UL;
  unsigned char more = 0U;
  short sensors = 0;
  uint32_t ok_samples = 0U;
  uint32_t elapsed_ms = 0U;
  float pitch_sum = 0.0f;

  if (!g_mpu_ready)
  {
    return false;
  }

  while ((ok_samples < CORE_BOOT_PITCH_ZERO_SAMPLES) && (elapsed_ms < CORE_BOOT_PITCH_ZERO_TIMEOUT_MS))
  {
    if (dmp_read_fifo(gyro, accel, quat, &timestamp, &sensors, &more) == 0)
    {
      pitch_sum += Core_QuaternionToPitchRad(quat);
      ok_samples++;
    }
    else
    {
      HAL_Delay(2U);
      elapsed_ms += 2U;
    }
  }

  if (ok_samples == 0U)
  {
    return false;
  }

  g_pitch_offset_rad = pitch_sum / (float)ok_samples;
  g_pitch_integral = 0.0f;
  g_pitch_prev_error = 0.0f;
  g_speed_integral = 0.0f;
  g_speed_prev_error = 0.0f;
  g_pitch_rad = 0.0f;
  g_pitch_deg = 0.0f;

  printf("[CORE] auto zero pitch_offset_rad=%.4f (%lu samples)\r\n",
         (double)g_pitch_offset_rad,
         (unsigned long)ok_samples);
  return true;
}

static float Core_Clamp(float value, float min_value, float max_value)
{
  if (value < min_value)
  {
    return min_value;
  }
  if (value > max_value)
  {
    return max_value;
  }
  return value;
}

static float Core_NormalizeAngle(float angle)
{
  while (angle >= CORE_TWO_PI)
  {
    angle -= CORE_TWO_PI;
  }
  while (angle < -CORE_PI)
  {
    angle += CORE_TWO_PI;
  }
  while (angle > CORE_PI)
  {
    angle -= CORE_TWO_PI;
  }
  return angle;
}

static float Core_QuaternionToPitchRad(const long *quat)
{
  float qw;
  float qx;
  float qy;
  float qz;
  float sinp;

  qw = (float)quat[0] / 1073741824.0f;
  qx = (float)quat[1] / 1073741824.0f;
  qy = (float)quat[2] / 1073741824.0f;
  qz = (float)quat[3] / 1073741824.0f;

  sinp = 2.0f * (qw * qy - qz * qx);
  if (sinp >= 1.0f)
  {
    return CORE_PI * 0.5f;
  }
  if (sinp <= -1.0f)
  {
    return -CORE_PI * 0.5f;
  }

  return asinf(sinp);
}

static void Core_InitMpu(void)
{
  struct int_param_s int_param = {0};
  uint8_t whoami = 0U;
  uint8_t detected_addr = 0U;
  static const int8_t orientation_mtx[9] = {
    1, 0, 0,
    0, 1, 0,
    0, 0, 1
  };
  uint16_t orientation_scalar = 0U;
  uint32_t i2c68_ok = 0U;
  uint32_t i2c69_ok = 0U;
  uint32_t i2c_err = 0U;
  uint32_t probe_try = 0U;
  int ret = 0;

  g_imu_init_stage = 1U;
  g_imu_init_last_ret = 0;

  i2c68_ok = (HAL_I2C_IsDeviceReady(&hi2c3, (0x68U << 1), 2U, 10U) == HAL_OK) ? 1U : 0U;
  i2c69_ok = (HAL_I2C_IsDeviceReady(&hi2c3, (0x69U << 1), 2U, 10U) == HAL_OK) ? 1U : 0U;

  for (probe_try = 0U; probe_try < 5U; probe_try++)
  {
    if (Core_ProbeMpuWhoAmI(&whoami, &detected_addr))
    {
      break;
    }
    HAL_Delay(2U);
  }

  i2c68_ok = (HAL_I2C_IsDeviceReady(&hi2c3, (0x68U << 1), 3U, 20U) == HAL_OK) ? 1U : 0U;
  i2c69_ok = (HAL_I2C_IsDeviceReady(&hi2c3, (0x69U << 1), 3U, 20U) == HAL_OK) ? 1U : 0U;

  if (probe_try < 5U)
  {
    printf("[CORE] probe 0x%02X whoami=0x%02X\r\n", detected_addr, whoami);
  }
  else
  {
    i2c_err = HAL_I2C_GetError(&hi2c3);
    printf("[CORE] probe fail i2c3_err=0x%08lX\r\n", (unsigned long)i2c_err);
  }
  printf("[CORE] i2c_probe_imu 0x68=%lu 0x69=%lu\r\n",
         (unsigned long)i2c68_ok,
         (unsigned long)i2c69_ok);

  g_imu_init_stage = 2U;
  ret = mpu_init(&int_param);
  if (ret != 0)
  {
    g_imu_init_stage = 12U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] MPU init failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 3U;
  ret = mpu_set_sensors(INV_XYZ_GYRO | INV_XYZ_ACCEL);
  if (ret != 0)
  {
    g_imu_init_stage = 23U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] MPU sensor enable failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 34U;
  ret = mpu_set_sample_rate(CORE_MPU_SAMPLE_RATE_HZ);
  if (ret != 0)
  {
    g_imu_init_stage = 24U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] MPU sample rate set failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 35U;
  ret = mpu_set_lpf(CORE_MPU_DLPF_HZ);
  if (ret != 0)
  {
    g_imu_init_stage = 25U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] MPU DLPF set failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }
  printf("[CORE] MPU sample_rate=%uHz DLPF=%uHz\r\n", CORE_MPU_SAMPLE_RATE_HZ, CORE_MPU_DLPF_HZ);

  g_imu_init_stage = 31U;
  ret = dmp_load_motion_driver_firmware();
  if (ret != 0)
  {
    g_imu_init_stage = 13U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] DMP firmware load failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 4U;
  orientation_scalar = Core_OrientationMatrixToScalar(orientation_mtx);
  ret = dmp_set_orientation(orientation_scalar);
  if (ret != 0)
  {
    g_imu_init_stage = 14U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] DMP orientation set failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }
  printf("[CORE] DMP orientation scalar=0x%03X\r\n", orientation_scalar);

  g_imu_init_stage = 5U;
  ret = dmp_enable_feature(CORE_DMP_FEATURES);
  if (ret != 0)
  {
    g_imu_init_stage = 15U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] DMP feature enable failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 6U;
  ret = dmp_set_fifo_rate(CORE_DMP_FIFO_RATE_HZ);
  if (ret != 0)
  {
    g_imu_init_stage = 16U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] DMP fifo rate set failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 7U;
  ret = mpu_set_dmp_state(1U);
  if (ret != 0)
  {
    g_imu_init_stage = 17U;
    g_imu_init_last_ret = (int32_t)ret;
    printf("[CORE] MPU DMP enable failed ret=%d\r\n", ret);
    g_mpu_ready = false;
    return;
  }

  g_imu_init_stage = 100U;
  g_mpu_ready = true;
  printf("[CORE] MPU6050 DMP ready\r\n");
}

void Core_ControlInit(void)
{
  if (g_core_inited)
  {
    return;
  }

  /* Init angle sensors on hardware I2C1 (M1) and I2C2 (M2) */
  AS5600_Init(&g_encoder1, &hi2c1);
  AS5600_Init(&g_encoder2, &hi2c2);

  /* Init FOC controllers: M1 on TIM3, M2 on TIM4, both 3-ch on same timer */
  FOC_Init(&g_foc1,
           &htim3, TIM_CHANNEL_1,
           &htim3, TIM_CHANNEL_2,
           &htim3, TIM_CHANNEL_3,
           &g_encoder1);
  FOC_Init(&g_foc2,
           &htim4, TIM_CHANNEL_1,
           &htim4, TIM_CHANNEL_2,
           &htim4, TIM_CHANNEL_3,
           &g_encoder2);

  g_foc1.deadband_enable = 0; /* 禁用偏置死区补偿，保持双轮对称平滑 */

  FOC_StartPwm(&g_foc1);
  FOC_StartPwm(&g_foc2);

  /* Align sensors: apply d-axis voltage 2 s, record zero electric angle */
  FOC_AlignSensor(&g_foc1, 7, -1);
  FOC_AlignSensor(&g_foc2, 7, -1);

  g_motor1_target_rps = 0.0f;
  g_motor2_target_rps = 0.0f;

  Core_InitMpu();
  g_pitch_rad = 0.0f;
  g_pitch_deg = 0.0f;
  g_pitch_offset_rad = 0.0f;
  g_pitch_integral = 0.0f;
  g_pitch_prev_error = 0.0f;
  g_pitch_rate_rad_s = 0.0f;
  g_pitch_prev_sample_rad = 0.0f;
  g_imu_prev_tick = HAL_GetTick();
  g_balance_kp = CORE_BALANCE_KP_DEFAULT;
  g_balance_ki = CORE_BALANCE_KI_DEFAULT;
  g_balance_kd = CORE_BALANCE_KD_DEFAULT;
  g_speed_target_rps = 0.0f;
  g_speed_integral = 0.0f;
  g_speed_prev_error = 0.0f;
  g_speed_kp = CORE_SPEED_KP_DEFAULT;
  g_speed_ki = CORE_SPEED_KI_DEFAULT;
  g_speed_kd = CORE_SPEED_KD_DEFAULT;
  g_imu_sample_valid = false;
  g_imu_ok_count = 0U;
  g_imu_fail_count = 0U;
  g_imu_stale_ms = 0U;

  if (g_mpu_ready)
  {
    if (!Core_AutoZeroPitchAtBoot())
    {
      printf("[CORE] auto zero skipped, keep pitch_offset_rad=%.4f\r\n",
             (double)g_pitch_offset_rad);
    }
  }

  g_core_inited = true;
}

void Core_ImuUpdate1ms(void)
{
  short gyro[3] = {0};
  short accel[3] = {0};
  long quat[4] = {0};
  long quat_latest[4] = {0};
  unsigned long timestamp = 0UL;
  unsigned char more = 0U;
  short sensors = 0;
  bool got_sample = false;

  if (!g_core_inited || !g_mpu_ready)
  {
    g_imu_sample_valid = false;
    return;
  }

  /* 排空 FIFO，只使用最新一帧，避免积压引起相位滞后 */
  while (dmp_read_fifo(gyro, accel, quat, &timestamp, &sensors, &more) == 0)
  {
    quat_latest[0] = quat[0];
    quat_latest[1] = quat[1];
    quat_latest[2] = quat[2];
    quat_latest[3] = quat[3];
    got_sample = true;
    if (more == 0U)
    {
      break;
    }
  }

  if (!got_sample)
  {
    g_imu_fail_count++;
    if (g_imu_stale_ms < 2000U)
    {
      g_imu_stale_ms++;
    }
    else
    {
      g_imu_sample_valid = false;
    }
    return;
  }

  (void)gyro;
  (void)accel;
  (void)timestamp;
  (void)sensors;

  g_pitch_rad = Core_NormalizeAngle(Core_QuaternionToPitchRad(quat_latest) - g_pitch_offset_rad);
  g_pitch_deg = g_pitch_rad * 180.0f / CORE_PI;

  uint32_t now_tick = HAL_GetTick();
  float dt_sample = (float)(now_tick - g_imu_prev_tick) * 0.001f;
  if ((dt_sample >= 0.005f) && (dt_sample <= 0.050f))
  {
    float raw_rate = (g_pitch_rad - g_pitch_prev_sample_rad) / dt_sample;
    /* 采用一阶低通滤波平滑角速度，避免 100Hz 离散采样量化噪声 */
    g_pitch_rate_rad_s = (g_pitch_rate_rad_s * 0.6f) + (raw_rate * 0.4f);
  }
  g_pitch_prev_sample_rad = g_pitch_rad;
  g_imu_prev_tick = now_tick;

  g_imu_ok_count++;
  g_imu_stale_ms = 0U;
  g_imu_sample_valid = true;
}

void Core_BalanceStep1ms(void)
{
  float pitch_error;
  float pitch_rate;
  float wheel_cmd_rps;
  float measured_fwd_rps;
  float speed_error;
  float speed_deriv;
  float speed_pitch_bias;
  float balance_target;

  if (!g_core_inited)
  {
    return;
  }

  if (!g_imu_sample_valid)
  {
    g_pitch_integral = 0.0f;
    g_pitch_prev_error = 0.0f;
    g_speed_integral = 0.0f;
    g_speed_prev_error = 0.0f;
    Core_SetTargetSpeed(0.0f);
    Core_SetTargetSpeed2(0.0f);
    return;
  }

  /* -------- 速度环（外环）：目标速度 -> 俯仰角偏置 -------- */
  /* 正向速度 = M1 正转 + M2 反转（M2 物理安装反向，speed_lpf 为负） */
  measured_fwd_rps = (g_foc1.speed_lpf.y_prev - g_foc2.speed_lpf.y_prev) / (2.0f * CORE_TWO_PI);

  speed_error = g_speed_target_rps - measured_fwd_rps;

  g_speed_integral += speed_error * CORE_DT_S;
  g_speed_integral = Core_Clamp(g_speed_integral, -CORE_SPEED_INTEGRAL_LIMIT, CORE_SPEED_INTEGRAL_LIMIT);

  speed_deriv = (speed_error - g_speed_prev_error) / CORE_DT_S;
  g_speed_prev_error = speed_error;

  /* 速度环输出为俯仰角偏置：正偏置 = 前倾目标（加速前进） */
  speed_pitch_bias = (g_speed_kp * speed_error) +
                     (g_speed_ki * g_speed_integral) +
                     (g_speed_kd * speed_deriv);
  speed_pitch_bias = Core_Clamp(speed_pitch_bias, -CORE_SPEED_MAX_PITCH_BIAS_RAD, CORE_SPEED_MAX_PITCH_BIAS_RAD);

  /* -------- 平衡环（内环）：(目标角 + 速度偏置) - 实测角 -------- */
  balance_target = CORE_BALANCE_TARGET_PITCH_RAD + speed_pitch_bias;
  pitch_error = balance_target - g_pitch_rad;

  /* 跌倒保护：超过阈值说明已无法恢复，停止输出并清除积分 */
  if ((g_pitch_rad > CORE_BALANCE_FALL_ANGLE_RAD) || (g_pitch_rad < -CORE_BALANCE_FALL_ANGLE_RAD))
  {
    g_pitch_integral = 0.0f;
    g_pitch_prev_error = pitch_error;
    g_speed_integral = 0.0f;
    g_speed_prev_error = speed_error;
    Core_SetTargetSpeed(0.0f);
    Core_SetTargetSpeed2(0.0f);
    return;
  }

  /* 条件积分：只在输出未饱和时积分，避免积分阻碍反向恢复 */
  {
    float unclamped = (g_balance_kp * pitch_error) + (g_balance_ki * g_pitch_integral);
    bool saturated = (unclamped >= CORE_BALANCE_MAX_RPS) || (unclamped <= -CORE_BALANCE_MAX_RPS);
    bool same_sign = ((pitch_error > 0.0f) == (g_pitch_integral > 0.0f));
    if (!saturated || !same_sign)
    {
      g_pitch_integral += pitch_error * CORE_DT_S;
    }
  }
  g_pitch_integral = Core_Clamp(g_pitch_integral, -CORE_BALANCE_INTEGRAL_LIMIT, CORE_BALANCE_INTEGRAL_LIMIT);

  /* 误差微分项：d(pitch_error)/dt = - d(g_pitch_rad)/dt = -g_pitch_rate_rad_s
   * 采用真实采样时间间隔计算并连续滤波保持，避免 100Hz 采样在 1kHz 循环中差分归零产生方波冲击 */
  pitch_rate = -g_pitch_rate_rad_s;
  g_pitch_prev_error = pitch_error;

  wheel_cmd_rps = (g_balance_kp * pitch_error) +
                  (g_balance_ki * g_pitch_integral) +
                  (g_balance_kd * pitch_rate);
  wheel_cmd_rps = Core_Clamp(wheel_cmd_rps, -CORE_BALANCE_MAX_RPS, CORE_BALANCE_MAX_RPS);

  Core_SetTargetSpeed(wheel_cmd_rps);
  Core_SetTargetSpeed2(wheel_cmd_rps);

  /* VOFA+ JustFloat: 每 10ms 发一帧
   * CH0: 机身角 (rad)
   * CH1: 目标角 (rad)
   * CH2: 电压目标 Uq (V)
   * CH3: 角速度 (rad/s, M1 speed_lpf)
   * CH4: M1 速度 (rps)
   * CH5: M2 速度 (rps)
   */
  {
    static uint32_t s_vofa_div = 0U;
    s_vofa_div++;
    if (s_vofa_div >= 10U)
    {
      s_vofa_div = 0U;

      float frame[6];
      static const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

      frame[0] = g_pitch_rad;
      frame[1] = balance_target;
      frame[2] = sqrtf(g_foc1.Ualpha * g_foc1.Ualpha + g_foc1.Ubeta * g_foc1.Ubeta);
      frame[3] = g_foc1.speed_lpf.y_prev;
      frame[4] = g_foc1.speed_lpf.y_prev / CORE_TWO_PI;
      frame[5] = -g_foc2.speed_lpf.y_prev / CORE_TWO_PI;

      HAL_UART_Transmit(&huart2, (uint8_t *)frame, sizeof(frame), 20U);
      HAL_UART_Transmit(&huart2, (const uint8_t *)tail, sizeof(tail), 5U);
    }
  }
}

void Core_ControlStep1ms(void)
{
  Core_ImuUpdate1ms();
  Core_BalanceStep1ms();
}

/* -------- Motor wrapper API -------- */

void Core_SetTargetSpeed(float rps)
{
  g_motor1_target_rps = rps;
}

void Core_SetTargetSpeed2(float rps)
{
  g_motor2_target_rps = rps;
}

float Core_GetTargetSpeed(void)
{
  return g_motor1_target_rps;
}

/* FOC velocity is in rad/s; convert to rps for callers */
float Core_GetMeasuredSpeed(void)
{
  return g_foc1.speed_lpf.y_prev / (2.0f * CORE_PI);
}

float Core_GetMeasuredSpeed2(void)
{
  return -g_foc2.speed_lpf.y_prev / (2.0f * CORE_PI);
}

void Core_MotorStep(void)
{
  float cmd1 = g_motor1_target_rps * 2.0f * CORE_PI;
  float cmd2 = -g_motor2_target_rps * 2.0f * CORE_PI;

  FOC_StartFOC(&g_foc1, cmd1);
  FOC_StartFOC(&g_foc2, cmd2);
}

/* |Uq| = sqrt(Ualpha^2 + Ubeta^2) since FOC_SetTorque sets Ud=0 */
float Core_GetMotorUq(void)
{
  return sqrtf(g_foc1.Ualpha * g_foc1.Ualpha + g_foc1.Ubeta * g_foc1.Ubeta);
}

bool Core_GetMotorAngleValid(void)
{
  /* 200ms 内未收到新值视为传感器故障 */
  return (HAL_GetTick() - g_encoder1.angle_prev_ts) < 200U;
}

uint16_t Core_GetMotorRawAngle(void)
{
  /* AS5600 12-bit, full scale 4096 = 360° */
  float mech = AS5600_GetMechanicalAngle(&g_encoder1);
  if (mech < 0.0f) { mech = 0.0f; }
  return (uint16_t)(mech * 4096.0f / (2.0f * CORE_PI));
}

float Core_GetMotorUq2(void)
{
  return sqrtf(g_foc2.Ualpha * g_foc2.Ualpha + g_foc2.Ubeta * g_foc2.Ubeta);
}

bool Core_GetMotorAngleValid2(void)
{
  return (HAL_GetTick() - g_encoder2.angle_prev_ts) < 200U;
}

uint16_t Core_GetMotorRawAngle2(void)
{
  float mech = AS5600_GetMechanicalAngle(&g_encoder2);
  if (mech < 0.0f) { mech = 0.0f; }
  return (uint16_t)(mech * 4096.0f / (2.0f * CORE_PI));
}

bool Core_GetMotorAssistActive(void)
{
  return false;
}

/* -------- Pitch / PID accessors (unchanged) -------- */

float Core_GetPitchRad(void)
{
  return g_pitch_rad;
}

float Core_GetPitchDeg(void)
{
  return g_pitch_deg;
}

void Core_SetPitchOffsetRad(float offset_rad)
{
  g_pitch_offset_rad = offset_rad;
  g_pitch_integral = 0.0f;
  g_pitch_prev_error = 0.0f;
}

float Core_GetPitchOffsetRad(void)
{
  return g_pitch_offset_rad;
}

void Core_SetBalancePid(float kp, float ki, float kd)
{
  g_balance_kp = kp;
  g_balance_ki = ki;
  g_balance_kd = kd;
  g_pitch_integral = 0.0f;
  g_pitch_prev_error = 0.0f;
}

void Core_GetBalancePid(float *kp, float *ki, float *kd)
{
  if (kp != NULL)
  {
    *kp = g_balance_kp;
  }
  if (ki != NULL)
  {
    *ki = g_balance_ki;
  }
  if (kd != NULL)
  {
    *kd = g_balance_kd;
  }
}

void Core_ResetBalanceIntegrator(void)
{
  g_pitch_integral = 0.0f;
  g_pitch_prev_error = 0.0f;
}

/* -------- 速度环接口 -------- */

void Core_SetSpeedTarget(float rps)
{
  g_speed_target_rps = rps;
}

float Core_GetSpeedTarget(void)
{
  return g_speed_target_rps;
}

void Core_SetSpeedPid(float kp, float ki, float kd)
{
  g_speed_kp = kp;
  g_speed_ki = ki;
  g_speed_kd = kd;
  g_speed_integral = 0.0f;
  g_speed_prev_error = 0.0f;
}

void Core_GetSpeedPid(float *kp, float *ki, float *kd)
{
  if (kp != NULL)
  {
    *kp = g_speed_kp;
  }
  if (ki != NULL)
  {
    *ki = g_speed_ki;
  }
  if (kd != NULL)
  {
    *kd = g_speed_kd;
  }
}

void Core_ResetSpeedIntegrator(void)
{
  g_speed_integral = 0.0f;
  g_speed_prev_error = 0.0f;
}

bool Core_IsImuReady(void)
{
  return g_mpu_ready;
}

bool Core_IsImuSampleValid(void)
{
  return g_imu_sample_valid;
}

uint32_t Core_GetImuOkCount(void)
{
  return g_imu_ok_count;
}

uint32_t Core_GetImuFailCount(void)
{
  return g_imu_fail_count;
}

uint32_t Core_GetImuInitStage(void)
{
  return g_imu_init_stage;
}

int32_t Core_GetImuInitLastRet(void)
{
  return g_imu_init_last_ret;
}
