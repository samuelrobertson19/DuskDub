#include "../dsp/diffusion.h"

#include "../dsp/dsp_utils.h"

namespace
{
static const size_t kMaxSampleRate = 96000;
static const size_t kMaxAllpassMs = 10;
static const size_t kAllpassBufferSize =
    (kMaxAllpassMs * kMaxSampleRate) / 1000 + 8;

static float s_ap1_buffer[kAllpassBufferSize];
static float s_ap2_buffer[kAllpassBufferSize];
static float s_ap3_buffer[kAllpassBufferSize];
static float s_ap4_buffer[kAllpassBufferSize];
} // namespace

DiffusionCore::DiffusionCore()
{
    sample_rate_ = 48000.0f;
    gain_ = 0.74f;
}

void DiffusionCore::Init(float sample_rate)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    SetAmount(0.74f);

    ap1_.Init(sample_rate_, s_ap1_buffer, kAllpassBufferSize, 3.1f, gain_);
    ap2_.Init(sample_rate_, s_ap2_buffer, kAllpassBufferSize, 4.7f, gain_);
    ap3_.Init(sample_rate_, s_ap3_buffer, kAllpassBufferSize, 6.9f, gain_);
    ap4_.Init(sample_rate_, s_ap4_buffer, kAllpassBufferSize, 9.8f, gain_);
}

void DiffusionCore::SetAmount(float a)
{
    gain_ = DspClamp(a, 0.0f, 0.99f);
    ap1_.SetFeedback(gain_);
    ap2_.SetFeedback(gain_);
    ap3_.SetFeedback(gain_);
    ap4_.SetFeedback(gain_);
}

float DiffusionCore::Process(float x)
{
    float y = ap1_.Process(x);
    y = ap2_.Process(y);
    y = ap3_.Process(y);
    y = ap4_.Process(y);
    return y;
}

DiffusionCore::AllpassStage::AllpassStage()
{
    sample_rate_ = 48000.0f;
    buffer_ = nullptr;
    buffer_size_ = 0;
    write_idx_ = 0;
    delay_samples_ = 1;
    g_ = 0.74f;
}

void DiffusionCore::AllpassStage::Init(float sample_rate,
                                       float* buffer,
                                       size_t buffer_size,
                                       float delay_ms,
                                       float g)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    buffer_ = buffer;
    buffer_size_ = buffer_size;
    write_idx_ = 0;
    delay_samples_ = DspMsToSamples(delay_ms, sample_rate_);
    if(delay_samples_ < 1)
        delay_samples_ = 1;
    if(delay_samples_ >= buffer_size_)
        delay_samples_ = buffer_size_ - 1;
    g_ = g;

    if(buffer_ && buffer_size_ > 0)
    {
        for(size_t i = 0; i < buffer_size_; ++i)
            buffer_[i] = 0.0f;
    }
}

void DiffusionCore::AllpassStage::SetFeedback(float g)
{
    g_ = g;
}

float DiffusionCore::AllpassStage::Process(float x)
{
    if(!buffer_ || buffer_size_ < 2)
        return x;

    const size_t read_idx =
        (write_idx_ + buffer_size_ - delay_samples_) % buffer_size_;

    const float z = buffer_[read_idx];
    const float y = -g_ * x + z;
    buffer_[write_idx_] = x + g_ * y;

    write_idx_++;
    if(write_idx_ >= buffer_size_)
        write_idx_ = 0;

    return y;
}
