#pragma once

#include <cstddef>
#include <cmath>

#include "dsp_utils.h"
#include "tone_damping.h"

class DubSnareExciter
{
public:
    DubSnareExciter()
    {
        sample_rate_ = 48000.0f;
        inv_sample_rate_ = 1.0f / 48000.0f;
        amount_ = 0.0f;
        env_ = 0.0f;
        attack_coeff_ = 0.0f;
        release_coeff_ = 0.0f;
        threshold_ = 0.02f;
        burst_env_ = 0.0f;
        burst_decay_ = 0.0f;
        burst_samples_ = 0;
        burst_count_ = 0;
        z1_ = 0.0f;
    }

    void Init(float sample_rate)
    {
        sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
        inv_sample_rate_ = 1.0f / sample_rate_;

        const float attack_ms = 2.0f;
        const float release_ms = 40.0f;
        const float attack_tau = attack_ms * 0.001f;
        const float release_tau = release_ms * 0.001f;
        attack_coeff_ = 1.0f - std::exp(-1.0f / (attack_tau * sample_rate_));
        release_coeff_ = 1.0f - std::exp(-1.0f / (release_tau * sample_rate_));

        const float burst_ms = 28.0f;
        burst_samples_ = static_cast<int>(burst_ms * sample_rate_ * 0.001f);
        if(burst_samples_ < 1)
            burst_samples_ = 1;
        burst_decay_ = std::exp(-1.0f / (0.020f * sample_rate_));

        threshold_ = 0.02f;
        env_ = 0.0f;
        burst_env_ = 0.0f;
        burst_count_ = 0;
        z1_ = 0.0f;

        bright_lpf_.Init();
        bright_lpf_.SetFilterMode(daisysp::OnePole::FILTER_MODE_LOW_PASS);
        float norm = 6000.0f * inv_sample_rate_;
        if(norm > 0.497f)
            norm = 0.497f;
        if(norm < 0.0f)
            norm = 0.0f;
        bright_lpf_.SetFrequency(norm);

        mid_lpf_.Init();
        mid_lpf_.SetFilterMode(daisysp::OnePole::FILTER_MODE_LOW_PASS);
        norm = 1000.0f * inv_sample_rate_;
        if(norm > 0.497f)
            norm = 0.497f;
        if(norm < 0.0f)
            norm = 0.0f;
        mid_lpf_.SetFrequency(norm);
    }

    void SetAmount(float a)
    {
        amount_ = DspClamp(a, 0.0f, 1.0f);
    }

    float Process(float x)
    {
        const float hp = x - z1_;
        z1_ = x;

        const float in = std::fabs(hp);
        if(in > env_)
            env_ += attack_coeff_ * (in - env_);
        else
            env_ += release_coeff_ * (in - env_);

        if(env_ > threshold_ && burst_count_ <= 0)
        {
            burst_count_ = burst_samples_;
            burst_env_ = env_;
        }

        float burst = 0.0f;
        if(burst_count_ > 0)
        {
            burst_env_ *= burst_decay_;
            burst_count_--;
            const float bright = bright_lpf_.Process(hp);
            const float mid = mid_lpf_.Process(hp);
            const float band = bright - mid;
            burst = band * burst_env_ * amount_;
        }

        return burst;
    }

private:
    float sample_rate_;
    float inv_sample_rate_;
    float amount_;
    float env_;
    float attack_coeff_;
    float release_coeff_;
    float threshold_;
    float burst_env_;
    float burst_decay_;
    int burst_samples_;
    int burst_count_;
    float z1_;
    daisysp::OnePole bright_lpf_;
    daisysp::OnePole mid_lpf_;
};

class CrossFeedbackTank
{
public:
    CrossFeedbackTank()
    {
        sample_rate_ = 48000.0f;
        write_idx_a_ = 0;
        write_idx_b_ = 0;
        delay_samples_a_ = 1;
        delay_samples_b_ = 1;
        g_base_ = 0.55f;
        g_effective_ = 0.55f;
        decay_ = 0.5f;
        damping_ = 0.5f;
        bloom_ = 1.0f;
    }

    void Init(float sample_rate)
    {
        sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;

        delay_samples_a_ = DspMsToSamples(137.0f, sample_rate_);
        delay_samples_b_ = DspMsToSamples(211.0f, sample_rate_);
        if(delay_samples_a_ < 1)
            delay_samples_a_ = 1;
        if(delay_samples_b_ < 1)
            delay_samples_b_ = 1;
        if(delay_samples_a_ >= kBufferSize)
            delay_samples_a_ = kBufferSize - 1;
        if(delay_samples_b_ >= kBufferSize)
            delay_samples_b_ = kBufferSize - 1;

        write_idx_a_ = 0;
        write_idx_b_ = 0;

        for(size_t i = 0; i < kBufferSize; ++i)
        {
            buffer_a_[i] = 0.0f;
            buffer_b_[i] = 0.0f;
        }

        damping_a_.Init(sample_rate_);
        damping_b_.Init(sample_rate_);
        SetDecay(0.5f);
        SetDamping(0.5f);
    }

    void SetDecay(float d)
    {
        decay_ = DspClamp(d, 0.0f, 1.0f);
        g_base_ = 0.25f + decay_ * (0.88f - 0.25f);
        if(g_base_ > 0.95f)
            g_base_ = 0.95f;
        UpdateBloomGain_();
        UpdateDampingTarget_();
    }

    void SetDamping(float d)
    {
        damping_ = DspClamp(d, 0.0f, 1.0f);
        UpdateDampingTarget_();
    }

    void SetBloom(float b)
    {
        bloom_ = fmaxf(b, 0.0f);
        UpdateBloomGain_();
    }

    float Process(float x)
    {
        const size_t read_idx_a =
            (write_idx_a_ + kBufferSize - delay_samples_a_) % kBufferSize;
        const size_t read_idx_b =
            (write_idx_b_ + kBufferSize - delay_samples_b_) % kBufferSize;

        const float read_a = buffer_a_[read_idx_a];
        const float read_b = buffer_b_[read_idx_b];

        const float damp_a = damping_a_.Process(read_a);
        const float damp_b = damping_b_.Process(read_b);

        buffer_a_[write_idx_a_] = x + damp_b * g_effective_;
        buffer_b_[write_idx_b_] = x + damp_a * g_effective_;

        write_idx_a_++;
        if(write_idx_a_ >= kBufferSize)
            write_idx_a_ = 0;
        write_idx_b_++;
        if(write_idx_b_ >= kBufferSize)
            write_idx_b_ = 0;

        return 0.5f * (damp_a + damp_b);
    }

private:
    void UpdateDampingTarget_()
    {
        float mix = 0.45f * decay_ + 0.25f * damping_;
        mix = DspClamp(mix, 0.0f, 1.0f);
        const float cutoff = 15000.0f + (1800.0f - 15000.0f) * mix;
        damping_a_.SetCutoff(cutoff);
        damping_b_.SetCutoff(cutoff);
    }

    void UpdateBloomGain_()
    {
        float delta = (bloom_ - 1.0f) * 0.5f;
        float g = g_base_ + delta;

        if(g < 0.4f)
            g = 0.4f;
        if(g > 0.95f)
            g = 0.95f;

        g_effective_ = g;
    }

    enum
    {
        kMaxSampleRate = 96000,
        kMaxDelayMs = 220,
        kBufferSize = (kMaxDelayMs * kMaxSampleRate) / 1000 + 8
    };

    float sample_rate_;
    size_t write_idx_a_;
    size_t write_idx_b_;
    size_t delay_samples_a_;
    size_t delay_samples_b_;
    float g_base_;
    float g_effective_;
    float decay_;
    float damping_;
    float bloom_;

    float buffer_a_[kBufferSize];
    float buffer_b_[kBufferSize];

    DampingFilter damping_a_;
    DampingFilter damping_b_;
};
