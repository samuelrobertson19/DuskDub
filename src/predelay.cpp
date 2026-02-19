#include "../dsp/predelay.h"

#include <cmath>

#include "../dsp/dsp_utils.h"

PredelayWithDrift::PredelayWithDrift()
{
    rng_state_ = 0x12345678u;
    sample_rate_ = 48000.0f;
    sample_rate_ms_ = 48.0f;
    buffer_ = nullptr;
    buffer_size_ = 0;
    write_idx_ = 0;
    max_delay_samples_ = 0;

    base_delay_ms_ = 40.0f;

    slow_drift_depth_ms_ = 1.5f;
    slow_drift_hold_sec_ = 6.0f;
    slow_drift_slew_sec_ = 3.0f;
    slow_current_ms_ = 0.0f;
    slow_target_ms_ = 0.0f;
    slow_slew_step_ms_ = 0.0f;
    slow_hold_samples_ = 1;
    slow_slew_samples_ = 1;
    slow_hold_remaining_ = 0;
    slow_slew_remaining_ = 0;

    micro_jitter_depth_ms_ = 0.2f;
    micro_jitter_lpf_hz_ = 0.8f;
    jitter_state_ = 0.0f;
    jitter_coeff_ = 0.999f;
}

void PredelayWithDrift::Init(float sample_rate, float* buffer, size_t buffer_size)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    sample_rate_ms_ = sample_rate_ * 0.001f;
    buffer_ = buffer;
    buffer_size_ = buffer_size;
    write_idx_ = 0;
    max_delay_samples_ = buffer_size_ > 4 ? buffer_size_ - 4 : 0;

    // Clear buffer once at init to avoid startup garbage
    if(buffer_ && buffer_size_ > 0)
    {
        for(size_t i = 0; i < buffer_size_; ++i)
            buffer_[i] = 0.0f;
    }

    SetBaseDelayMs(60.0f);
    SetSlowDriftDepthMs(1.2f);
    SetSlowDriftHoldSec(8.0f);
    SetSlowDriftSlewSec(4.0f);
    SetMicroJitterDepthMs(0.02f);
    SetMicroJitterLpfHz(1.0f);

    slow_current_ms_ = 0.0f;
    slow_target_ms_ = RandSigned_() * slow_drift_depth_ms_;
    BeginSlew_();
    jitter_state_ = 0.0f;
}

void PredelayWithDrift::SetBaseDelayMs(float base_delay_ms)
{
    if(base_delay_ms < 0.0f)
        base_delay_ms = 0.0f;
    base_delay_ms_ = base_delay_ms;
}

void PredelayWithDrift::SetSlowDriftDepthMs(float depth_ms)
{
    if(depth_ms < 0.0f)
        depth_ms = 0.0f;
    slow_drift_depth_ms_ = depth_ms;
}

void PredelayWithDrift::SetSlowDriftHoldSec(float hold_sec)
{
    if(hold_sec < 0.0f)
        hold_sec = 0.0f;
    slow_drift_hold_sec_ = hold_sec;
    slow_hold_samples_ = SecToSamples_(slow_drift_hold_sec_);
    if(slow_hold_samples_ < 1)
        slow_hold_samples_ = 1;
}

void PredelayWithDrift::SetSlowDriftSlewSec(float slew_sec)
{
    if(slew_sec < 0.0f)
        slew_sec = 0.0f;
    slow_drift_slew_sec_ = slew_sec;
    slow_slew_samples_ = SecToSamples_(slow_drift_slew_sec_);
    if(slow_slew_samples_ < 1)
        slow_slew_samples_ = 1;
}

void PredelayWithDrift::SetMicroJitterDepthMs(float depth_ms)
{
    if(depth_ms < 0.0f)
        depth_ms = 0.0f;
    micro_jitter_depth_ms_ = depth_ms;
}

void PredelayWithDrift::SetMicroJitterLpfHz(float lpf_hz)
{
    if(lpf_hz < 0.0f)
        lpf_hz = 0.0f;
    micro_jitter_lpf_hz_ = lpf_hz;
    if(micro_jitter_lpf_hz_ <= 0.0f)
        jitter_coeff_ = 1.0f;
    else
        jitter_coeff_ = std::exp(-6.283185307179586f * micro_jitter_lpf_hz_ / sample_rate_);
}

float PredelayWithDrift::Process(float in)
{
    if(!buffer_ || buffer_size_ < 4)
        return in;

    buffer_[write_idx_] = in;

    UpdateSlowDrift_();

    const float noise = RandSigned_();
    jitter_state_ = jitter_coeff_ * jitter_state_ + (1.0f - jitter_coeff_) * noise;
    const float micro_jitter_ms = jitter_state_ * micro_jitter_depth_ms_;

    float delay_ms = base_delay_ms_ + slow_current_ms_ + micro_jitter_ms;
    if(delay_ms < 0.0f)
        delay_ms = 0.0f;

    float delay_samples = delay_ms * sample_rate_ms_;
    if(delay_samples > static_cast<float>(max_delay_samples_))
        delay_samples = static_cast<float>(max_delay_samples_);

    float read_pos = static_cast<float>(write_idx_) - delay_samples;
    while(read_pos < 0.0f)
        read_pos += static_cast<float>(buffer_size_);
    while(read_pos >= static_cast<float>(buffer_size_))
        read_pos -= static_cast<float>(buffer_size_);

    const int i0 = static_cast<int>(read_pos);
    const float frac = read_pos - static_cast<float>(i0);

    const float xm1 = DspReadWrapped(buffer_, buffer_size_, i0 - 1);
    const float x0 = DspReadWrapped(buffer_, buffer_size_, i0);
    const float x1 = DspReadWrapped(buffer_, buffer_size_, i0 + 1);
    const float x2 = DspReadWrapped(buffer_, buffer_size_, i0 + 2);

    const float out = DspCubicInterp(xm1, x0, x1, x2, frac);

    write_idx_++;
    if(write_idx_ >= buffer_size_)
        write_idx_ = 0;

    return out;
}

float PredelayWithDrift::RandSigned_()
{
    rng_state_ = rng_state_ * 1664525u + 1013904223u;
    const uint32_t v = rng_state_ >> 9;
    const float f = static_cast<float>(v) * (1.0f / 8388608.0f);
    return (f * 2.0f) - 1.0f;
}

int32_t PredelayWithDrift::SecToSamples_(float sec) const
{
    return static_cast<int32_t>(sec * sample_rate_);
}

void PredelayWithDrift::BeginSlew_()
{
    slow_slew_remaining_ = slow_slew_samples_;
    if(slow_slew_remaining_ < 1)
        slow_slew_remaining_ = 1;
    slow_slew_step_ms_ =
        (slow_target_ms_ - slow_current_ms_) / static_cast<float>(slow_slew_remaining_);
}

void PredelayWithDrift::UpdateSlowDrift_()
{
    if(slow_slew_remaining_ > 0)
    {
        slow_current_ms_ += slow_slew_step_ms_;
        slow_slew_remaining_--;
        if(slow_slew_remaining_ == 0)
            slow_hold_remaining_ = slow_hold_samples_;
        return;
    }

    if(slow_hold_remaining_ > 0)
    {
        slow_hold_remaining_--;
        return;
    }

    slow_target_ms_ = RandSigned_() * slow_drift_depth_ms_;
    BeginSlew_();
}
