#include "../dsp/feedback.h"

#include "../dsp/dsp_utils.h"

namespace
{
static const size_t kMaxSampleRate = 96000;
static const size_t kDelayMs = 170;
static const size_t kBufferSize =
    (kDelayMs * kMaxSampleRate) / 1000 + 8;
static const float kCutoffBright = 12000.0f;
static const float kCutoffDark = 1200.0f;

static float s_feedback_buffer[kBufferSize];
} // namespace

FeedbackTank::FeedbackTank()
{
    sample_rate_ = 48000.0f;
    write_idx_ = 0;
    delay_samples_ = 1;
    g_ = 0.55f;
    buffer_ = nullptr;
    buffer_size_ = 0;
    decay_ = 0.5f;
    damping_ = 0.5f;
}

void FeedbackTank::Init(float sample_rate)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    buffer_ = s_feedback_buffer;
    buffer_size_ = kBufferSize;
    delay_samples_ = DspMsToSamples(static_cast<float>(kDelayMs), sample_rate_);
    if(delay_samples_ < 1)
        delay_samples_ = 1;
    if(delay_samples_ >= buffer_size_)
        delay_samples_ = buffer_size_ - 1;
    write_idx_ = 0;
    damping_filter_.Init(sample_rate_);
    SetDecay(0.5f);
    SetDamping(0.5f);

    for(size_t i = 0; i < buffer_size_; ++i)
        buffer_[i] = 0.0f;
}

void FeedbackTank::SetDecay(float d)
{
    decay_ = DspClamp(d, 0.0f, 1.0f);
    g_ = 0.25f + decay_ * (0.85f - 0.25f);
    if(g_ > 0.99f)
        g_ = 0.99f;
    UpdateDampingTarget_();
}

void FeedbackTank::SetDamping(float d)
{
    damping_ = DspClamp(d, 0.0f, 1.0f);
    UpdateDampingTarget_();
}

float FeedbackTank::Process(float input)
{
    if(!buffer_ || buffer_size_ < 2)
        return input;

    const size_t read_idx =
        (write_idx_ + buffer_size_ - delay_samples_) % buffer_size_;
    const float y = buffer_[read_idx];
    const float y_damped = damping_filter_.Process(y);
    buffer_[write_idx_] = input + y_damped * g_;

    write_idx_++;
    if(write_idx_ >= buffer_size_)
        write_idx_ = 0;

    // Return damped signal so the audible tail darkens naturally.
    return y_damped;
}

void FeedbackTank::UpdateDampingTarget_()
{
    float mix = 0.65f * decay_ + 0.35f * damping_;
    mix = DspClamp(mix, 0.0f, 1.0f);
    const float cutoff = kCutoffBright + (kCutoffDark - kCutoffBright) * mix;
    damping_filter_.SetCutoff(cutoff);
}
