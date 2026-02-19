#pragma once

#include "Filters/onepole.h"

class DampingFilter
{
public:
    DampingFilter();

    void Init(float sample_rate);
    void SetCutoff(float hz);
    float Process(float x);

private:
    float sample_rate_;
    float inv_sample_rate_;
    float target_hz_;
    float current_hz_;
    float smooth_coeff_;
    daisysp::OnePole lpf_;
};

class TiltEQ
{
public:
    TiltEQ();

    void Init(float sample_rate);
    void SetTone(float t);
    float Process(float x);

private:
    float sample_rate_;
    float inv_sample_rate_;
    float pivot_hz_;
    float tone_;
    float low_gain_;
    float high_gain_;
    daisysp::OnePole lpf_;
};
