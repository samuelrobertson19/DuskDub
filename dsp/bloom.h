#pragma once

class BloomMapping
{
public:
    float Process(float env) const
    {

        float bloom = 1.0f - env * 4.0f;
        if (bloom < 0.0f)
            bloom = 0.0f;
        else if (bloom > 1.0f)
            bloom = 1.0f;

        return bloom * bloom;
    }
};
