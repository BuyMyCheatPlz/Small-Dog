#ifndef FOC_H
#define FOC_H

#include "main.h"
#include "string.h"
#include "stdio.h"
#include "as5600.h"
#include "pid.h"
#include "lowpass_filter.h"

#define _3PI_2 4.71238898038f

typedef struct
{
    float voltage_power_supply; // 电源电压
    uint8_t pole_pairs;         // 极对数
    float zero_electric_angle;  // 电角度零点(电角度为0时的机械角度)
    int8_t encoder_dir;
    uint8_t deadband_enable;    // 1: 启用 1V 偏置死区补偿，0: 禁用

    TIM_HandleTypeDef *A_htim;
    uint16_t A_channel;
    TIM_HandleTypeDef *B_htim;
    uint16_t B_channel;
    TIM_HandleTypeDef *C_htim;
    uint16_t C_channel;

    PID_t pid;
    LowPassFilter speed_lpf;
    AS5600_t *encoder;

    float shaft_angle;
    float Ualpha;
    float Ubeta;
    float Ua;
    float Ub;
    float Uc;
    float dc_a;
    float dc_b;
    float dc_c;
} FOC_t;

void FOC_Init(FOC_t *foc,
              TIM_HandleTypeDef *A_htim, uint16_t A_channel,
              TIM_HandleTypeDef *B_htim, uint16_t B_channel,
              TIM_HandleTypeDef *C_htim, uint16_t C_channel,
              AS5600_t *encoder);
void FOC_StartPwm(FOC_t *foc);
void FOC_SetZeroElectricAngle(FOC_t *foc, float angle);
void FOC_AlignSensor(FOC_t *foc, uint8_t pole_pairs, int8_t encoder_dir);
void FOC_SetPwm(FOC_t *foc, float Ua, float Ub, float Uc);
void FOC_StartFOC(FOC_t *foc, float target_speed);
void FOC_Idle(FOC_t *foc);

#define _constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#endif // FOC_H
