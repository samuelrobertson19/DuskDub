#include "../dsp/early.h"

#include "../dsp/dsp_utils.h"

EarlyReflections::EarlyReflections()
{
    sample_rate_ = 48000.0f;
    sample_rate_ms_ = 48.0f;
    buffer_ = nullptr;
    buffer_size_ = 0;
    write_idx_ = 0;
    max_delay_samples_ = 0;
    for(int i = 0; i < kNumTaps; ++i)
        taps_[i] = 0.0f;
}

void EarlyReflections::Init(float sample_rate, float* buffer, size_t buffer_size)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    sample_rate_ms_ = sample_rate_ * 0.001f;
    buffer_ = buffer;
    buffer_size_ = buffer_size;
    write_idx_ = 0;
    max_delay_samples_ = buffer_size_ > 4 ? buffer_size_ - 4 : 0;

    if(buffer_ && buffer_size_ > 0)
    {
        for(size_t i = 0; i < buffer_size_; ++i)
            buffer_[i] = 0.0f;
    }

    taps_[0] = 6.7f * sample_rate_ms_;
    taps_[1] = 11.9f * sample_rate_ms_;
    taps_[2] = 18.4f * sample_rate_ms_;
    taps_[3] = 26.3f * sample_rate_ms_;
    taps_[4] = 34.8f * sample_rate_ms_;
    taps_[5] = 43.1f * sample_rate_ms_;
}

float EarlyReflections::Process(float input)
{
    if(!buffer_ || buffer_size_ < 4)
        return input;

    buffer_[write_idx_] = input;

    float sum = 0.0f;
    for(int i = 0; i < kNumTaps; ++i)
    {
        float delay_samples = taps_[i];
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

        sum += DspCubicInterp(xm1, x0, x1, x2, frac);
    }

    write_idx_++;
    if(write_idx_ >= buffer_size_)
        write_idx_ = 0;

    return sum * 0.35f;
}
