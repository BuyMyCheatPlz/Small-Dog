#ifndef AS5600_H
#define AS5600_H

#include "main.h"
#include "i2c.h"
#include "lowpass_filter.h"
#include <stdbool.h>

typedef struct {
    I2C_HandleTypeDef *hi2c;

    uint32_t angle_prev_ts;
    float angle_prev;
    float full_rotations;

    float vel_angle_prev;
    float vel_full_rotations;
    float vel_angle_prev_ts;
} AS5600_t;

void AS5600_Init(AS5600_t *as5600, I2C_HandleTypeDef *hi2c);
float AS5600_ReadAngle(AS5600_t *as5600);
float AS5600_GetRadians(AS5600_t *as5600);
bool AS5600_SensorUpdate(AS5600_t *as5600);
float AS5600_GetAngle(AS5600_t *as5600);
float AS5600_GetVelocity(AS5600_t *as5600);
float AS5600_GetMechanicalAngle(AS5600_t *as5600);
float AS5600_GetFilteredVelocity(AS5600_t *as5600, LowPassFilter *filter);

#endif
