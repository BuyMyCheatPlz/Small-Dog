#include "main.h"
#include "mt6701.h"
#include "math.h"
#include "lowpass_filter.h"
#include <string.h>

#define MT6701_ADDR 0x06u
#define ANGLE_REG 0x03
#define PI 3.14159265358979323846

static void MT6701_EnableGpioClock(GPIO_TypeDef *port)
{
    if (port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else if (port == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    }
}

static void MT6701_Delay(void)
{
    volatile uint8_t i;
    for (i = 0; i < 20; i++) {
        __NOP();
    }
}

static void MT6701_SDA_Output(MT6701_t *mt6701)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = mt6701->GPIO_Pin_SDA;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(mt6701->GPIOx_SDA, &GPIO_InitStruct);
}

static void MT6701_SDA_Input(MT6701_t *mt6701)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = mt6701->GPIO_Pin_SDA;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(mt6701->GPIOx_SDA, &GPIO_InitStruct);
}

static void MT6701_SCL_H(MT6701_t *mt6701) { HAL_GPIO_WritePin(mt6701->GPIOx_SCL, mt6701->GPIO_Pin_SCL, GPIO_PIN_SET); }
static void MT6701_SCL_L(MT6701_t *mt6701) { HAL_GPIO_WritePin(mt6701->GPIOx_SCL, mt6701->GPIO_Pin_SCL, GPIO_PIN_RESET); }
static void MT6701_SDA_H(MT6701_t *mt6701) { HAL_GPIO_WritePin(mt6701->GPIOx_SDA, mt6701->GPIO_Pin_SDA, GPIO_PIN_SET); }
static void MT6701_SDA_L(MT6701_t *mt6701) { HAL_GPIO_WritePin(mt6701->GPIOx_SDA, mt6701->GPIO_Pin_SDA, GPIO_PIN_RESET); }
static GPIO_PinState MT6701_SDA_R(MT6701_t *mt6701) { return HAL_GPIO_ReadPin(mt6701->GPIOx_SDA, mt6701->GPIO_Pin_SDA); }

static void MT6701_I2C_Start(MT6701_t *mt6701)
{
    MT6701_SDA_Output(mt6701);
    MT6701_SDA_H(mt6701);
    MT6701_SCL_H(mt6701);
    MT6701_Delay();
    MT6701_SDA_L(mt6701);
    MT6701_Delay();
    MT6701_SCL_L(mt6701);
}

static void MT6701_I2C_Stop(MT6701_t *mt6701)
{
    MT6701_SDA_Output(mt6701);
    MT6701_SCL_L(mt6701);
    MT6701_SDA_L(mt6701);
    MT6701_Delay();
    MT6701_SCL_H(mt6701);
    MT6701_Delay();
    MT6701_SDA_H(mt6701);
    MT6701_Delay();
}

static uint8_t MT6701_I2C_WriteByte(MT6701_t *mt6701, uint8_t data)
{
    uint8_t i;
    MT6701_SDA_Output(mt6701);

    for (i = 0; i < 8; i++) {
        MT6701_SCL_L(mt6701);
        if ((data & 0x80u) != 0u) {
            MT6701_SDA_H(mt6701);
        } else {
            MT6701_SDA_L(mt6701);
        }
        data <<= 1;
        MT6701_Delay();
        MT6701_SCL_H(mt6701);
        MT6701_Delay();
    }

    MT6701_SCL_L(mt6701);
    MT6701_SDA_Input(mt6701);
    MT6701_Delay();
    MT6701_SCL_H(mt6701);
    MT6701_Delay();

    i = (MT6701_SDA_R(mt6701) == GPIO_PIN_RESET) ? 1u : 0u; // ACK=1

    MT6701_SCL_L(mt6701);
    MT6701_SDA_Output(mt6701);
    return i;
}

static uint8_t MT6701_I2C_ReadByte(MT6701_t *mt6701, uint8_t ack)
{
    uint8_t i;
    uint8_t data = 0;

    MT6701_SDA_Input(mt6701);
    for (i = 0; i < 8; i++) {
        data <<= 1;
        MT6701_SCL_L(mt6701);
        MT6701_Delay();
        MT6701_SCL_H(mt6701);
        MT6701_Delay();
        if (MT6701_SDA_R(mt6701) == GPIO_PIN_SET) {
            data |= 0x01u;
        }
    }

    MT6701_SCL_L(mt6701);
    MT6701_SDA_Output(mt6701);
    if (ack != 0u) {
        MT6701_SDA_L(mt6701); // ACK
    } else {
        MT6701_SDA_H(mt6701); // NACK
    }
    MT6701_Delay();
    MT6701_SCL_H(mt6701);
    MT6701_Delay();
    MT6701_SCL_L(mt6701);
    MT6701_SDA_H(mt6701);

    return data;
}

static uint8_t MT6701_ReadRegs(MT6701_t *mt6701, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    if ((mt6701 == NULL) || (buf == NULL) || (len == 0u)) {
        return 0u;
    }

    MT6701_I2C_Start(mt6701);
    if (MT6701_I2C_WriteByte(mt6701, (uint8_t)((MT6701_ADDR << 1) | 0u)) == 0u) {
        MT6701_I2C_Stop(mt6701);
        return 0u;
    }
    if (MT6701_I2C_WriteByte(mt6701, reg) == 0u) {
        MT6701_I2C_Stop(mt6701);
        return 0u;
    }

    MT6701_I2C_Start(mt6701);
    if (MT6701_I2C_WriteByte(mt6701, (uint8_t)((MT6701_ADDR << 1) | 1u)) == 0u) {
        MT6701_I2C_Stop(mt6701);
        return 0u;
    }

    for (i = 0; i < len; i++) {
        buf[i] = MT6701_I2C_ReadByte(mt6701, (i < (len - 1u)) ? 1u : 0u);
    }
    MT6701_I2C_Stop(mt6701);
    return 1u;
}

void MT6701_Init(MT6701_t *mt6701,
                 GPIO_TypeDef *GPIOx_SCL, uint16_t GPIO_Pin_SCL,
                 GPIO_TypeDef *GPIOx_SDA, uint16_t GPIO_Pin_SDA)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    uint32_t now_ts;
    float init_angle;

    if (mt6701 == NULL) {
        return;
    }

    memset(mt6701, 0, sizeof(MT6701_t));
    mt6701->GPIOx_SCL = GPIOx_SCL;
    mt6701->GPIO_Pin_SCL = GPIO_Pin_SCL;
    mt6701->GPIOx_SDA = GPIOx_SDA;
    mt6701->GPIO_Pin_SDA = GPIO_Pin_SDA;

    MT6701_EnableGpioClock(GPIOx_SCL);
    MT6701_EnableGpioClock(GPIOx_SDA);

    GPIO_InitStruct.Pin = mt6701->GPIO_Pin_SCL;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(mt6701->GPIOx_SCL, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = mt6701->GPIO_Pin_SDA;
    HAL_GPIO_Init(mt6701->GPIOx_SDA, &GPIO_InitStruct);

    MT6701_SCL_H(mt6701);
    MT6701_SDA_H(mt6701);

    now_ts = HAL_GetTick();
    mt6701->angle_prev_ts = now_ts;
    mt6701->vel_angle_prev_ts = (float)now_ts;

    init_angle = MT6701_GetRadians(mt6701);
    if (init_angle >= 0.0f) {
        mt6701->angle_prev = init_angle;
        mt6701->vel_angle_prev = init_angle;
    }
}

float MT6701_ReadAngle(MT6701_t *mt6701)
{
    uint8_t data[2];
    uint16_t raw_angle;
    if (MT6701_ReadRegs(mt6701, ANGLE_REG, data, 2u) != 0u)
    {

        raw_angle = (data[0] << 6) | (data[1] >> 2);

        return (float)raw_angle * 360.0f / 16384.0f;
    }
        return -1.0f; // 读取失败
}

float MT6701_GetRadians(MT6701_t *mt6701)
{
    uint8_t data[2];
    if (MT6701_ReadRegs(mt6701, ANGLE_REG, data, 2u) != 0u)
    {
        uint16_t raw_data = (data[0] << 6) | (data[1] >> 2);
        return ((float)raw_data / 16384.0f) * 2.0f * PI;
    }
    return -1.0f;
}

void MT6701_SensorUpdate(MT6701_t *mt6701)
{
    float val = MT6701_GetRadians(mt6701);
    if (val < 0.0f) {
        return;
    }

    mt6701->angle_prev_ts = HAL_GetTick();
    float d_angle = val - mt6701->angle_prev;
    if (fabsf(d_angle) > (0.8f * 2.0f * PI))
    {
        mt6701->full_rotations += (d_angle > 0) ? -1 : 1;
    }
    mt6701->angle_prev = val;
}

float MT6701_GetAngle(MT6701_t *mt6701){
    return (float)mt6701->full_rotations * 2 * PI + mt6701->angle_prev;
}

float MT6701_GetVelocity(MT6701_t *mt6701) {
    // 计算采样时间
    float Ts = (mt6701->angle_prev_ts - mt6701->vel_angle_prev_ts)*1e-3f;
    // 快速修复奇怪的情况（微溢出）
    if(Ts <= 0) Ts = 1e-3f;
    // 速度计算
    float vel = ( (float)(mt6701->full_rotations - mt6701->vel_full_rotations)*2*PI + (mt6701->angle_prev - mt6701->vel_angle_prev) ) / Ts;    
    // 保存变量以待将来使用
    mt6701->vel_angle_prev = mt6701->angle_prev;
    mt6701->vel_full_rotations = mt6701->full_rotations;
    mt6701->vel_angle_prev_ts = mt6701->angle_prev_ts;
    return vel;
}

float MT6701_GetMechanicalAngle(MT6701_t *mt6701) {
    return mt6701->angle_prev;
}

float MT6701_GetFilteredVelocity(MT6701_t *mt6701, LowPassFilter *filter) {
    float vel = MT6701_GetVelocity(mt6701);
    return LowPassFilter_Update(filter, vel);
}
