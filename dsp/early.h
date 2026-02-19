#pragma once

#include <cstddef>

class EarlyReflections
{
public:
    EarlyReflections();

    void Init(float sample_rate, float* buffer, size_t buffer_size);
    float Process(float input);

private:
    enum { kNumTaps = 6 };

    float sample_rate_;
    float sample_rate_ms_;
    float* buffer_;
    size_t buffer_size_;
    size_t write_idx_;
    size_t max_delay_samples_;
    float taps_[kNumTaps];
};
