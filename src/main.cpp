/** Demonstration of running audio through the codec 
 *  Passes the audio input directly out to the audio output.
 */
#include "daisy_seed.h"
#include "../dsp/envelope.h"
#include "../dsp/bloom.h"
#include "../dsp/predelay.h"
#include "../dsp/early.h"
#include "../dsp/diffusion.h"
#include "../dsp/feedback_tank2.h"
#include "../dsp/tone_damping.h"
#include "../dsp/bloom_mod.h"
#include "../dsp/dsp_utils.h"

using namespace daisy;

static DaisySeed hw;
static PredelayWithDrift predelay;
static EarlyReflections early_reflections;
static DiffusionCore diffusion;
static CrossFeedbackTank tank;
static TiltEQ tone;
static DubSnareExciter exciter;
static EnvelopeFollower env;
static BloomMapping bloom_map;
static BloomMod bloom_mod;

static float base_diffusion = 0.74f;
static float smoothed_bloom = 1.0f;

// Temporary exciter bypass until hardware switch is wired.
#define EXCITER_ENABLED_DEFAULT 1
static bool exciter_enabled = (EXCITER_ENABLED_DEFAULT != 0);
static float exciter_mix = 1.0f;
static float exciter_mix_target = 1.0f;
static float exciter_mix_alpha = 0.0f;

// Global reverb bypass (wet only)
static bool reverb_enabled = true;
static float wet_ramp = 1.0f;
static float wet_ramp_target = 1.0f;
static float wet_ramp_alpha = 0.0f;

// Final mix & output trim
static float mix = 0.35f;
static float output_trim = 0.9f;

// Safe for up to 140 ms at 96kHz
static constexpr size_t kMaxDelayMs = 140;
static constexpr size_t kMaxSampleRate = 96000;
static constexpr size_t kPredelayBufferSize =
    (kMaxDelayMs * kMaxSampleRate) / 1000 + 8;

static float predelay_buffer[kPredelayBufferSize];

static constexpr size_t kMaxEarlyMs = 50;
static constexpr size_t kEarlyBufferSize =
    (kMaxEarlyMs * kMaxSampleRate) / 1000 + 8;

static float early_buffer[kEarlyBufferSize];

void AudioCallback(AudioHandle::InputBuffer in,
                   AudioHandle::OutputBuffer out,
                   size_t size)
{
    float block_bloom_raw = 0.0f;

    // First pass: compute block-level bloom
    for(size_t i = 0; i < size; ++i)
    {
        float inL = in[0][i];

        const float env_val = env.Process(inL);
        const float bloom_raw = bloom_map.Process(env_val);
        block_bloom_raw += bloom_raw;
    }

    if(size > 0)
        block_bloom_raw /= static_cast<float>(size);
    smoothed_bloom = bloom_mod.Process(block_bloom_raw);

    // Apply bloom modulation for this block
    tank.SetBloom(smoothed_bloom);
    float diffusion_amount = base_diffusion + (smoothed_bloom - 0.5f) * 0.06f;
    diffusion_amount = DspClamp(diffusion_amount, 0.65f, 0.80f);
    diffusion.SetAmount(diffusion_amount);
    const float exc_scale = 0.7f + 0.3f * smoothed_bloom;

    // Second pass: audio processing
    for(size_t i = 0; i < size; ++i)
    {
        float inL = in[0][i];

        exciter_mix_target = exciter_enabled ? 1.0f : 0.0f;
        exciter_mix += exciter_mix_alpha * (exciter_mix_target - exciter_mix);

        float pre = predelay.Process(inL);
        float early = early_reflections.Process(pre);
        float diff = diffusion.Process(early);
        float exc = exciter.Process(inL);
        float x_in = diff + exc * exciter_mix * exc_scale;
        float tank_out = tank.Process(x_in);

        float wet = pre + tone.Process(tank_out);

        wet_ramp_target = reverb_enabled ? 1.0f : 0.0f;
        wet_ramp += wet_ramp_alpha * (wet_ramp_target - wet_ramp);
        wet *= wet_ramp;

        const float dry = inL;
        const float dry_gain = std::cos(mix * 0.5f * M_PI);
        const float wet_gain = std::sin(mix * 0.5f * M_PI);
        float mixed = dry * dry_gain + wet * wet_gain;
        mixed *= output_trim;
        mixed = DspClamp(mixed, -1.0f, 1.0f);

        out[0][i] = mixed;
        out[1][i] = mixed;

    }
}

int main(void)
{
    hw.Init();
    float sr = hw.AudioSampleRate();

    predelay.Init(sr, predelay_buffer, kPredelayBufferSize);
    early_reflections.Init(sr, early_buffer, kEarlyBufferSize);
    diffusion.Init(sr);
    tank.Init(sr);
    tone.Init(sr);
    exciter.Init(sr);
    env.Init(sr);
    bloom_mod.Init(sr, 80.0f);

    // ===== SUNSET DUB STARTING POINT =====
    predelay.SetBaseDelayMs(60.0f);          // audible but natural
    predelay.SetSlowDriftDepthMs(1.2f);      // slow wandering
    predelay.SetSlowDriftHoldSec(8.0f);      // long memory hold
    predelay.SetSlowDriftSlewSec(4.0f);      // slow glide
    predelay.SetMicroJitterDepthMs(0.02f);   // CRITICAL: no chorus
    predelay.SetMicroJitterLpfHz(1.0f);      // very slow noise

    tank.SetDecay(0.7f);
    tank.SetDamping(0.5f);
    tone.SetTone(-0.2f);
    exciter.SetAmount(0.45f);

    // Soft bypass ramp (20-50 ms). Placeholder for future hardware switch.
    // exciter_enabled = (hw.ReadDigital(...) != 0);
    exciter_mix_alpha = 1.0f - std::exp(-1.0f / (sr * 0.03f));

    wet_ramp_alpha = 1.0f - std::exp(-1.0f / (sr * 0.04f));

    hw.StartAudio(AudioCallback);

    while(1) {}
}
