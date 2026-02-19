#pragma once

#include <cstddef>
#include <cstdint>

class PredelayWithDrift
{
public:
    PredelayWithDrift();

    void Init(float sample_rate, float* buffer, size_t buffer_size);
    void SetBaseDelayMs(float base_delay_ms);
    void SetSlowDriftDepthMs(float depth_ms);
    void SetSlowDriftHoldSec(float hold_sec);
    void SetSlowDriftSlewSec(float slew_sec);
    void SetMicroJitterDepthMs(float depth_ms);
    void SetMicroJitterLpfHz(float lpf_hz);
    float Process(float in);

private:
    uint32_t rng_state_;

    float sample_rate_;
    float sample_rate_ms_;
    float* buffer_;
    size_t buffer_size_;
    size_t write_idx_;
    size_t max_delay_samples_;

    float base_delay_ms_;

    float slow_drift_depth_ms_;
    float slow_drift_hold_sec_;
    float slow_drift_slew_sec_;
    float slow_current_ms_;
    float slow_target_ms_;
    float slow_slew_step_ms_;
    int32_t slow_hold_samples_;
    int32_t slow_slew_samples_;
    int32_t slow_hold_remaining_;
    int32_t slow_slew_remaining_;

    float micro_jitter_depth_ms_;
    float micro_jitter_lpf_hz_;
    float jitter_state_;
    float jitter_coeff_;

    float RandSigned_();
    int32_t SecToSamples_(float sec) const;
    void BeginSlew_();
    void UpdateSlowDrift_();
};
