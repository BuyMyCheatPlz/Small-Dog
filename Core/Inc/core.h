#ifndef __CORE_CONTROL_H__
#define __CORE_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

void Core_ControlInit(void);
void Core_ControlStep1ms(void);
void Core_ImuUpdate1ms(void);
void Core_BalanceStep1ms(void);
float Core_GetPitchRad(void);
float Core_GetPitchDeg(void);
void Core_SetPitchOffsetRad(float offset_rad);
float Core_GetPitchOffsetRad(void);
void Core_SetBalancePid(float kp, float ki, float kd);
void Core_GetBalancePid(float *kp, float *ki, float *kd);
void Core_ResetBalanceIntegrator(void);

/* 速度环接口 */
void Core_SetSpeedTarget(float rps);
float Core_GetSpeedTarget(void);
void Core_SetSpeedPid(float kp, float ki, float kd);
void Core_GetSpeedPid(float *kp, float *ki, float *kd);
void Core_ResetSpeedIntegrator(void);

bool Core_IsImuReady(void);
bool Core_IsImuSampleValid(void);
uint32_t Core_GetImuOkCount(void);
uint32_t Core_GetImuFailCount(void);
uint32_t Core_GetImuInitStage(void);
int32_t Core_GetImuInitLastRet(void);

/* Motor control wrappers (replace brushless_motor API) */
void Core_SetTargetSpeed(float rps);
void Core_SetTargetSpeed2(float rps);
float Core_GetTargetSpeed(void);
float Core_GetMeasuredSpeed(void);
float Core_GetMeasuredSpeed2(void);
void Core_MotorStep(void);
float Core_GetMotorUq(void);
float Core_GetMotorUq2(void);
bool Core_GetMotorAngleValid(void);
bool Core_GetMotorAngleValid2(void);
uint16_t Core_GetMotorRawAngle(void);
uint16_t Core_GetMotorRawAngle2(void);
bool Core_GetMotorAssistActive(void);

#ifdef __cplusplus
}
#endif

#endif /* __CORE_CONTROL_H__ */
