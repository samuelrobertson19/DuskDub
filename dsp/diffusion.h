#pragma once

#include <cstddef>

class DiffusionCore
{
public:
    DiffusionCore();

    void Init(float sample_rate);
    void SetAmount(float a);
    float Process(float x);

private:
    class AllpassStage
    {
    public:
        AllpassStage();

        void Init(float sample_rate,
                  float* buffer,
                  size_t buffer_size,
                  float delay_ms,
                  float g);
        void SetFeedback(float g);
        float Process(float x);

    private:
        float sample_rate_;
        float* buffer_;
        size_t buffer_size_;
        size_t write_idx_;
        size_t delay_samples_;
        float g_;
    };

    float sample_rate_;
    float gain_;

    AllpassStage ap1_;
    AllpassStage ap2_;
    AllpassStage ap3_;
    AllpassStage ap4_;
};
