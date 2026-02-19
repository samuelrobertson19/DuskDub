#pragma once

#include <cstddef>

float DspClamp(float x, float lo, float hi);
size_t DspMsToSamples(float ms, float sample_rate);
float DspReadWrapped(const float* buffer, size_t size, int idx);
float DspCubicInterp(float xm1, float x0, float x1, float x2, float frac);
