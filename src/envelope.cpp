#include "../dsp/envelope.h"

#include <cmath>

void EnvelopeFollower::Init(float sample_rate)
{
    sample_rate_ = sample_rate > 0.0f ? sample_rate : 48000.0f;
    env_ = 0.0f;
    SetAttackMs(12.0f);
    SetReleaseMs(120.0f);
}

void EnvelopeFollower::SetAttackMs(float attack_ms)
{
    attack_ms_ = attack_ms < 0.1f ? 0.1f : attack_ms;
    attack_coeff_ = CalcCoeff(attack_ms_ * 0.001f);
}

void EnvelopeFollower::SetReleaseMs(float release_ms)
{
    release_ms_ = release_ms < 0.1f ? 0.1f : release_ms;
    release_coeff_ = CalcCoeff(release_ms_ * 0.001f);
}

float EnvelopeFollower::Process(float input_sample)
{
    float input_level = input_sample * input_sample;

    // Adjusted dead-zone for squared signal
    if(input_level < 0.0000005f)
        input_level = 0.0f;

    if (input_level > env_)
        env_ += attack_coeff_ * (input_level - env_);
    else
        env_ += release_coeff_ * (input_level - env_);

    return sqrtf(env_);
}

float EnvelopeFollower::Value() const
{
    return env_;
}

float EnvelopeFollower::CalcCoeff(float tau_seconds) const
{
    return 1.0f - static_cast<float>(std::exp(-1.0f / (tau_seconds * sample_rate_)));
}
