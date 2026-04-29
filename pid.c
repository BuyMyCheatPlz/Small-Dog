#include "pid.h"

/**
 * @brief 计算PID控制输出
 * @param kp 比例增益
 * @param ki 积分增益
 * @param kd 微分增益
 * @param integral_limit 积分限幅
 */
void PID_Init(PID_t *pid, float kp, float ki, float kd, float integral_limit)
{
    if (pid == NULL) {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_limit = integral_limit;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

float PID_Compute(PID_t *pid, float target, float current, float dt)
{
    if (pid == NULL) {
        return 0.0f;
    }

    if (dt <= 0.0f) {
        dt = 0.001f;
    }

    float error = target - current;
    pid->integral += error * dt;
    // 积分限幅
    if (pid->integral > pid->integral_limit) pid->integral = pid->integral_limit;
    else if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    
    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    return pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
}
