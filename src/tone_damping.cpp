#include "../dsp/tone_damping.h"

#include <cmath>

#include "../dsp/dsp_utils.h"

namespace
{
static const float kDefaultPivotHz = 1700.0f;
static const float kSmoothTimeSec = 0.05f;
} // namespace

DampingFilter::DampingFilter()
{
    sample_rate_ = 48000.0f;
    inv_sample_rate_ = 1.0f / 48000.0f;
    target_hz_ = 12000.0f;
    current_hz_ = 12000.0f;
    smooth_coeff_ = 0.01f;
}

void DampingFilter::Init(float sample_rate)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    inv_sample_rate_ = 1.0f / sample_rate_;

    lpf_.Init();
    lpf_.SetFilterMode(daisysp::OnePole::FILTER_MODE_LOW_PASS);

    smooth_coeff_ = 1.0f - std::exp(-1.0f / (kSmoothTimeSec * sample_rate_));
    target_hz_ = 12000.0f;
    current_hz_ = target_hz_;

    float norm = current_hz_ * inv_sample_rate_;
    if(norm > 0.497f)
        norm = 0.497f;
    if(norm < 0.0f)
        norm = 0.0f;
    lpf_.SetFrequency(norm);
}

void DampingFilter::SetCutoff(float hz)
{
    target_hz_ = DspClamp(hz, 20.0f, 20000.0f);
}

float DampingFilter::Process(float x)
{
    current_hz_ += smooth_coeff_ * (target_hz_ - current_hz_);

    float norm = current_hz_ * inv_sample_rate_;
    if(norm > 0.497f)
        norm = 0.497f;
    if(norm < 0.0f)
        norm = 0.0f;
    lpf_.SetFrequency(norm);

    return lpf_.Process(x);
}

TiltEQ::TiltEQ()
{
    sample_rate_ = 48000.0f;
    inv_sample_rate_ = 1.0f / 48000.0f;
    pivot_hz_ = kDefaultPivotHz;
    tone_ = 0.0f;
    low_gain_ = 1.0f;
    high_gain_ = 1.0f;
}

void TiltEQ::Init(float sample_rate)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    inv_sample_rate_ = 1.0f / sample_rate_;

    lpf_.Init();
    lpf_.SetFilterMode(daisysp::OnePole::FILTER_MODE_LOW_PASS);
    pivot_hz_ = kDefaultPivotHz;

    float norm = pivot_hz_ * inv_sample_rate_;
    if(norm > 0.497f)
        norm = 0.497f;
    if(norm < 0.0f)
        norm = 0.0f;
    lpf_.SetFrequency(norm);

    SetTone(0.0f);
}

void TiltEQ::SetTone(float t)
{
    tone_ = DspClamp(t, -1.0f, 1.0f);

    low_gain_ = 1.0f - 0.35f * tone_;
    high_gain_ = 1.0f + 0.35f * tone_;

    low_gain_ = DspClamp(low_gain_, 0.7f, 1.2f);
    high_gain_ = DspClamp(high_gain_, 0.8f, 1.4f);
}

float TiltEQ::Process(float x)
{
    const float low = lpf_.Process(x);
    const float high = x - low;
    return low * low_gain_ + high * high_gain_;
}
