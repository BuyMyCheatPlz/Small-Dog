#include "foc.h"
#include <math.h>
#include <cmsis_os2.h>
#define PI 3.14159265358979323846
static float FOC_NormalizeAngle(float angle)
{
    float a = fmodf(angle, 2.0f * PI);
    return (a >= 0.0f) ? a : (a + 2.0f * PI);
}

static float FOC_ElectricalAngle(FOC_t *foc)
{
    if ((foc == NULL) || (foc->encoder == NULL)) {
        return 0.0f;
    }

    return FOC_NormalizeAngle((float)(foc->encoder_dir * foc->pole_pairs) * AS5600_GetMechanicalAngle(foc->encoder) - foc->zero_electric_angle);
}

static void FOC_SetTorque(FOC_t *foc, float Uq, float angle_el)
{
    float vcc, half_vcc, v_max, v_min, v_offset;

    if (foc == NULL) {
        return;
    }

    vcc = foc->voltage_power_supply;
    half_vcc = vcc / 2.0f;

    /* SVPWM allows up to Vcc/√3 ≈ 1.155 × (Vcc/2), giving ~15% more torque than SPWM */
    Uq = _constrain(Uq, -vcc / sqrtf(3.0f), vcc / sqrtf(3.0f));
    angle_el = FOC_NormalizeAngle(angle_el);

    foc->Ualpha = -Uq * sinf(angle_el);
    foc->Ubeta = Uq * cosf(angle_el);

    foc->Ua = foc->Ualpha + half_vcc;
    foc->Ub = (sqrtf(3.0f) * foc->Ubeta - foc->Ualpha) / 2.0f + half_vcc;
    foc->Uc = (-foc->Ualpha - sqrtf(3.0f) * foc->Ubeta) / 2.0f + half_vcc;

    /* Zero-sequence injection: shift all three phases so the midpoint stays at Vcc/2,
       fully utilising the DC bus without clipping any phase */
    v_max = foc->Ua;
    if (foc->Ub > v_max) { v_max = foc->Ub; }
    if (foc->Uc > v_max) { v_max = foc->Uc; }
    v_min = foc->Ua;
    if (foc->Ub < v_min) { v_min = foc->Ub; }
    if (foc->Uc < v_min) { v_min = foc->Uc; }
    v_offset = (v_max + v_min) / 2.0f - half_vcc;

    foc->Ua -= v_offset;
    foc->Ub -= v_offset;
    foc->Uc -= v_offset;

    FOC_SetPwm(foc, foc->Ua, foc->Ub, foc->Uc);
}

void FOC_Init(FOC_t *foc,
              TIM_HandleTypeDef *A_htim, uint16_t A_channel,
              TIM_HandleTypeDef *B_htim, uint16_t B_channel,
              TIM_HandleTypeDef *C_htim, uint16_t C_channel,
              AS5600_t *encoder)
{
    if (foc == NULL) {
        return;
    }

    memset(foc, 0, sizeof(FOC_t));

    foc->voltage_power_supply = 9.0f;
    foc->pole_pairs = 7;
    foc->zero_electric_angle = 0.0f;
    foc->encoder_dir = 1;

    foc->A_htim = A_htim;
    foc->A_channel = A_channel;
    foc->B_htim = B_htim;
    foc->B_channel = B_channel;
    foc->C_htim = C_htim;
    foc->C_channel = C_channel;
    foc->encoder = encoder;

    PID_Init(&foc->pid, 1.0f, 0.02f, 0.0f, 100.0f);
    LowPassFilter_Init(&foc->speed_lpf, 0.02f);
}

void FOC_StartPwm(FOC_t *foc)
{
    if (foc == NULL) {
        return;
    }

    HAL_TIM_PWM_Start(foc->A_htim, foc->A_channel);
    HAL_TIM_PWM_Start(foc->B_htim, foc->B_channel);
    HAL_TIM_PWM_Start(foc->C_htim, foc->C_channel);
}

void FOC_SetPwm(FOC_t *foc, float Ua, float Ub, float Uc)
{
    if (foc == NULL) {
        return;
    }

    foc->dc_a = _constrain(Ua / foc->voltage_power_supply, 0.0f, 1.0f);
    foc->dc_b = _constrain(Ub / foc->voltage_power_supply, 0.0f, 1.0f);
    foc->dc_c = _constrain(Uc / foc->voltage_power_supply, 0.0f, 1.0f);

    __HAL_TIM_SET_COMPARE(foc->A_htim, foc->A_channel, foc->dc_a * foc->A_htim->Init.Period);
    __HAL_TIM_SET_COMPARE(foc->B_htim, foc->B_channel, foc->dc_b * foc->B_htim->Init.Period);
    __HAL_TIM_SET_COMPARE(foc->C_htim, foc->C_channel, foc->dc_c * foc->C_htim->Init.Period);
}

void FOC_SetZeroElectricAngle(FOC_t *foc, float angle)
{
    if (foc == NULL) {
        return;
    }

    foc->zero_electric_angle = angle;
}

void FOC_AlignSensor(FOC_t *foc, uint8_t pole_pairs, int8_t encoder_dir)
{
    if ((foc == NULL) || (foc->encoder == NULL)) {
        return;
    }

    foc->pole_pairs = pole_pairs;
    foc->encoder_dir = encoder_dir;
    FOC_SetTorque(foc, 6.0f, _3PI_2);
    osDelay(2000);
    AS5600_SensorUpdate(foc->encoder);
    foc->zero_electric_angle = FOC_NormalizeAngle((float)(foc->encoder_dir * foc->pole_pairs) * AS5600_GetMechanicalAngle(foc->encoder));
    FOC_SetTorque(foc, 0.0f, _3PI_2);
}

void FOC_StartFOC(FOC_t *foc, float target_speed)
{
    float filtered_speed;
    float uq;
    float half_vcc;

    if ((foc == NULL) || (foc->encoder == NULL)) {
        return;
    }

    if (!AS5600_SensorUpdate(foc->encoder)) {
        /* I2C read failed: stale angle would lock the motor, cut torque immediately */
        foc->pid.integral   = 0.0f;
        foc->pid.prev_error = 0.0f;
        half_vcc = foc->voltage_power_supply / 2.0f;
        FOC_SetPwm(foc, half_vcc, half_vcc, half_vcc);
        return;
    }

    filtered_speed = LowPassFilter_Update(&foc->speed_lpf, AS5600_GetVelocity(foc->encoder));

    uq = PID_Compute(&foc->pid, target_speed, filtered_speed, 0.001f);
    FOC_SetTorque(foc, uq, FOC_ElectricalAngle(foc));
}

void FOC_Idle(FOC_t *foc)
{
    float half_vcc;

    if ((foc == NULL) || (foc->encoder == NULL)) {
        return;
    }

    /* 更新编码器保持速度估计有效 */
    AS5600_SensorUpdate(foc->encoder);
    LowPassFilter_Update(&foc->speed_lpf, AS5600_GetVelocity(foc->encoder));

    /* 清除 PID 状态，避免换向时积分对新方向的阻碍 */
    foc->pid.integral   = 0.0f;
    foc->pid.prev_error = 0.0f;

    /* 三相等占空比 = 零线间电压 = 零扭矩，电机自由惰转 */
    half_vcc = foc->voltage_power_supply / 2.0f;
    FOC_SetPwm(foc, half_vcc, half_vcc, half_vcc);
}
