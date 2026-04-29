#include "foc.h"
#include <math.h>
#include <cmsis_os2.h>
#define PI 3.14159265358979323846
static float FOC_NormalizeAngle(float angle)
{
    float a = fmodf(angle, 2.0f * PI); // 归一化到[0,2PI)
    return (a >= 0.0f) ? a : (a + 2.0f * PI);
}

static float FOC_ElectricalAngle(FOC_t *foc)
{
    if ((foc == NULL) || (foc->encoder == NULL)) {
        return 0.0f;
    }

    return FOC_NormalizeAngle((float)(foc->encoder_dir * foc->pole_pairs) * MT6701_GetMechanicalAngle(foc->encoder) - foc->zero_electric_angle);
}

static void FOC_SetTorque(FOC_t *foc, float Uq, float angle_el)
{
    if (foc == NULL) {
        return;
    }

    Uq = _constrain(Uq, -(foc->voltage_power_supply) / 2.0f, (foc->voltage_power_supply) / 2.0f);
    angle_el = FOC_NormalizeAngle(angle_el);

    // 帕克逆变换
    foc->Ualpha = -Uq * sinf(angle_el);
    foc->Ubeta = Uq * cosf(angle_el);

    // 克拉克逆变换
    foc->Ua = foc->Ualpha + foc->voltage_power_supply / 2.0f;
    foc->Ub = (sqrtf(3.0f) * foc->Ubeta - foc->Ualpha) / 2.0f + foc->voltage_power_supply / 2.0f;
    foc->Uc = (-foc->Ualpha - sqrtf(3.0f) * foc->Ubeta) / 2.0f + foc->voltage_power_supply / 2.0f;
    FOC_SetPwm(foc, foc->Ua, foc->Ub, foc->Uc);
}

/**
 * @brief 初始化FOC控制器
 * @param A_htim A相定时器句柄
 * @param A_channel A相定时器通道
 * @param B_htim B相定时器句柄
 * @param B_channel B相定时器通道
 * @param C_htim C相定时器句柄
 * @param C_channel C相定时器通道
 */
void FOC_Init(FOC_t *foc,
              TIM_HandleTypeDef *A_htim, uint16_t A_channel,
              TIM_HandleTypeDef *B_htim, uint16_t B_channel,
              TIM_HandleTypeDef *C_htim, uint16_t C_channel,
              MT6701_t *encoder)
{
    if (foc == NULL) {
        return;
    }

    memset(foc, 0, sizeof(FOC_t));

    foc->voltage_power_supply = 12.0f;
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

    PID_Init(&foc->pid, 0.2f, 0.1f, 0.0f, 100.0f);
    LowPassFilter_Init(&foc->speed_lpf, 0.01f);
}

void FOC_StartPwm(FOC_t *foc)
{
    if (foc == NULL) {
        return;
    }

    // 启动PWM输出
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
    FOC_SetTorque(foc, 6.0f, _3PI_2); // 起劲
    osDelay(2000);       // 保持2秒
    MT6701_SensorUpdate(foc->encoder);// 读取当前角度
    foc->zero_electric_angle = FOC_NormalizeAngle((float)(foc->encoder_dir * foc->pole_pairs) * MT6701_GetMechanicalAngle(foc->encoder));
    FOC_SetTorque(foc, 0.0f, _3PI_2);  //松劲（解除校准）
}

void FOC_StartFOC(FOC_t *foc, float target_speed)
{
    float filtered_speed;
    float uq;

    if ((foc == NULL) || (foc->encoder == NULL)) {
        return;
    }

    MT6701_SensorUpdate(foc->encoder);
    filtered_speed = LowPassFilter_Update(&foc->speed_lpf, MT6701_GetVelocity(foc->encoder));

    uq = PID_Compute(&foc->pid, target_speed, filtered_speed, 0.001f);
    FOC_SetTorque(foc, uq, FOC_ElectricalAngle(foc));   // 速度闭环
}
