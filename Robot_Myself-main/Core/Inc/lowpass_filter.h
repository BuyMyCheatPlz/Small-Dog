#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H

#include "main.h"
#include <stdint.h>

typedef struct
{
    float Tf;               //!< 低通滤波时间常数
    uint32_t timestamp_prev;//!< 最后执行时间戳
    float y_prev;           //!< 上一个循环中的过滤后的值
} LowPassFilter;

void LowPassFilter_Init(LowPassFilter *filter, float time_constant);
float LowPassFilter_Update(LowPassFilter *filter, float x);


#endif
