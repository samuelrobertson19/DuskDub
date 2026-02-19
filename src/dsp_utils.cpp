#include "../dsp/dsp_utils.h"

float DspClamp(float x, float lo, float hi)
{
    if(x < lo)
        return lo;
    if(x > hi)
        return hi;
    return x;
}

size_t DspMsToSamples(float ms, float sample_rate)
{
    const float samples = ms * (sample_rate * 0.001f);
    if(samples <= 0.0f)
        return 0;
    return static_cast<size_t>(samples + 0.5f);
}

float DspReadWrapped(const float* buffer, size_t size, int idx)
{
    int i = idx;
    while(i < 0)
        i += static_cast<int>(size);
    while(i >= static_cast<int>(size))
        i -= static_cast<int>(size);
    return buffer[static_cast<size_t>(i)];
}

float DspCubicInterp(float xm1, float x0, float x1, float x2, float frac)
{
    // Catmull-Rom spline
    const float c0 = x0;
    const float c1 = 0.5f * (x1 - xm1);
    const float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
    const float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
    return ((c3 * frac + c2) * frac + c1) * frac + c0;
}
