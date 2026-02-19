#pragma once

#include <cstddef>

#include "tone_damping.h"

class FeedbackTank
{
public:
    FeedbackTank();

    void Init(float sample_rate);
    void SetDecay(float d);
    void SetDamping(float d);
    float Process(float input);

private:
    void UpdateDampingTarget_();

    float sample_rate_;
    size_t write_idx_;
    size_t delay_samples_;
    float g_;
    float* buffer_;
    size_t buffer_size_;

    float decay_;
    float damping_;
    DampingFilter damping_filter_;
};
