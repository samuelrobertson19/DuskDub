#pragma once

class EnvelopeFollower
{
public:
    EnvelopeFollower() = default;

    void Init(float sample_rate);
    void SetAttackMs(float attack_ms);
    void SetReleaseMs(float release_ms);
    float Process(float input_sample);
    float Value() const;

private:
    float CalcCoeff(float tau_seconds) const;

    float sample_rate_ = 48000.0f;
    float env_ = 0.0f;

    float attack_ms_ = 12.0f;
    float release_ms_ = 120.0f;

    float attack_coeff_ = 0.0f;
    float release_coeff_ = 0.0f;
};
