#include "main.h"
#include "as5600.h"
#include "math.h"
#include "lowpass_filter.h"
#include <string.h>

/* AS5600: 7-bit address 0x36, angle register 0x0E (filtered output), 12-bit */
#define AS5600_ADDR      0x36u
#define AS5600_ANGLE_REG 0x0Eu
#define AS5600_RAW_MAX   4096.0f
#define PI               3.14159265358979323846

static uint8_t AS5600_ReadRegs(AS5600_t *as5600, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if ((as5600 == NULL) || (buf == NULL) || (len == 0u) || (as5600->hi2c == NULL)) {
        return 0u;
    }
    if (HAL_I2C_Mem_Read(as5600->hi2c,
                         (uint16_t)(AS5600_ADDR << 1),
                         reg,
                         I2C_MEMADD_SIZE_8BIT,
                         buf,
                         len,
                         5U) != HAL_OK) {
        /* I2C 出错时复位外设，恢复总线状态 */
        HAL_I2C_DeInit(as5600->hi2c);
        HAL_I2C_Init(as5600->hi2c);
        return 0u;
    }
    return 1u;
}

void AS5600_Init(AS5600_t *as5600, I2C_HandleTypeDef *hi2c)
{
    uint32_t now_ts;
    float init_angle;

    if (as5600 == NULL) {
        return;
    }

    memset(as5600, 0, sizeof(AS5600_t));
    as5600->hi2c = hi2c;

    now_ts = HAL_GetTick();
    as5600->angle_prev_ts = now_ts;
    as5600->vel_angle_prev_ts = (float)now_ts;

    init_angle = AS5600_GetRadians(as5600);
    if (init_angle >= 0.0f) {
        as5600->angle_prev = init_angle;
        as5600->vel_angle_prev = init_angle;
    }
}

/* 返回机械角度，单位：度（0~360）；失败返回 -1 */
float AS5600_ReadAngle(AS5600_t *as5600)
{
    uint8_t data[2];
    uint16_t raw_angle;

    if (AS5600_ReadRegs(as5600, AS5600_ANGLE_REG, data, 2u) != 0u) {
        /* 高字节仅低 4 位有效，低字节全 8 位有效 */
        raw_angle = (uint16_t)(((uint16_t)(data[0] & 0x0Fu) << 8) | data[1]);
        return (float)raw_angle * 360.0f / AS5600_RAW_MAX;
    }
    return -1.0f;
}

/* 返回机械角度，单位：弧度（0~2π）；失败返回 -1 */
float AS5600_GetRadians(AS5600_t *as5600)
{
    uint8_t data[2];

    if (AS5600_ReadRegs(as5600, AS5600_ANGLE_REG, data, 2u) != 0u) {
        uint16_t raw_data = (uint16_t)(((uint16_t)(data[0] & 0x0Fu) << 8) | data[1]);
        return ((float)raw_data / AS5600_RAW_MAX) * 2.0f * PI;
    }
    return -1.0f;
}

bool AS5600_SensorUpdate(AS5600_t *as5600)
{
    float val = AS5600_GetRadians(as5600);
    if (val < 0.0f) {
        return false;
    }

    as5600->angle_prev_ts = HAL_GetTick();
    float d_angle = val - as5600->angle_prev;
    if (fabsf(d_angle) > (0.8f * 2.0f * PI))
    {
        as5600->full_rotations += (d_angle > 0) ? -1 : 1;
    }
    as5600->angle_prev = val;
    return true;
}

float AS5600_GetAngle(AS5600_t *as5600)
{
    return (float)as5600->full_rotations * 2 * PI + as5600->angle_prev;
}

float AS5600_GetVelocity(AS5600_t *as5600)
{
    float Ts = (as5600->angle_prev_ts - as5600->vel_angle_prev_ts) * 1e-3f;
    if (Ts <= 0) Ts = 1e-3f;
    float vel = ((float)(as5600->full_rotations - as5600->vel_full_rotations) * 2 * PI +
                 (as5600->angle_prev - as5600->vel_angle_prev)) / Ts;
    as5600->vel_angle_prev = as5600->angle_prev;
    as5600->vel_full_rotations = as5600->full_rotations;
    as5600->vel_angle_prev_ts = as5600->angle_prev_ts;
    return vel;
}

float AS5600_GetMechanicalAngle(AS5600_t *as5600)
{
    return as5600->angle_prev;
}

float AS5600_GetFilteredVelocity(AS5600_t *as5600, LowPassFilter *filter)
{
    float vel = AS5600_GetVelocity(as5600);
    return LowPassFilter_Update(filter, vel);
}
