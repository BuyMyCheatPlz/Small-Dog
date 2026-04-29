#include "lowpass_filter.h"

void LowPassFilter_Init(LowPassFilter *filter, float time_constant)
{
    if (filter == NULL) {
        return;
    }

    filter->Tf = time_constant;
    filter->y_prev = 0.0f;
    filter->timestamp_prev = HAL_GetTick(); // 初始化为当前时间戳
}


float LowPassFilter_Update(LowPassFilter *filter, float x)
{
    uint32_t timestamp;
    float dt;
    float alpha;
    float y;

    if (filter == NULL) {
        return x;
    }

    timestamp = HAL_GetTick();
    dt = (float)(timestamp - filter->timestamp_prev) * 1e-3f;

    if (dt < 0.0f ) dt = 1e-3f;
    else if(dt > 0.3f) {
        filter->y_prev = x;
        filter->timestamp_prev = timestamp;
        return x;
    }

    alpha = filter->Tf / (filter->Tf + dt);
    y = alpha * filter->y_prev + (1.0f - alpha) * x;
    filter->y_prev = y;
    filter->timestamp_prev = timestamp;
    return y;
}
