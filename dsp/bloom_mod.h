#pragma once

#include <cmath>

#include "dsp_utils.h"

class BloomMod
{
public:
    BloomMod()
    {
        sample_rate_ = 48000.0f;
        alpha_ = 0.0f;
        state_ = 0.0f;
    }

    void Init(float sample_rate, float smoothing_ms = 80.0f)
    {
        sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
        if(smoothing_ms <= 0.0f)
        {
            alpha_ = 1.0f;
        }
        else
        {
            const float tau = smoothing_ms * 0.001f;
            alpha_ = 1.0f - std::exp(-1.0f / (tau * sample_rate_));
        }
        state_ = 1.0f;
    }

    float Process(float bloom_in)
    {
        const float b = DspClamp(bloom_in, 0.0f, 1.0f);
        state_ += alpha_ * (b - state_);
        return state_;
    }

private:
    float sample_rate_;
    float alpha_;
    float state_;
};
