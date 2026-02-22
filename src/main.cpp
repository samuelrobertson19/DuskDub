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
using namespace daisy::seed;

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

// ADC / control layer (block-rate)
static AdcChannelConfig adc_cfg[3];
static AnalogControl mix_ctrl;
static AnalogControl bloom_ctrl;
static AnalogControl pred_ctrl;
static Parameter mix_param;
static Parameter bloom_param;
static Parameter pred_param;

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


static void UpdateKnobs_PerBlock(float& mix_01,
                                 float& bloomDepth_01,
                                 float& predMacro_01)
{
    mix_ctrl.Process();
    bloom_ctrl.Process();
    pred_ctrl.Process();

    mix_01 = mix_param.Process();
    bloomDepth_01 = bloom_param.Process();
    predMacro_01 = pred_param.Process();

    mix_01 = DspClamp(mix_01, 0.0f, 1.0f);
    bloomDepth_01 = DspClamp(bloomDepth_01, 0.0f, 1.0f);
    predMacro_01 = DspClamp(predMacro_01, 0.0f, 1.0f);
}

void AudioCallback(AudioHandle::InputBuffer in,
                   AudioHandle::OutputBuffer out,
                   size_t size)
{
    float mix_01 = 0.0f;
    float bloomDepth_01 = 0.0f;
    float predMacro_01 = 0.0f;
    UpdateKnobs_PerBlock(mix_01, bloomDepth_01, predMacro_01);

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
    const float raw_permission = smoothed_bloom;
    const float effective_permission =
        1.0f + bloomDepth_01 * (raw_permission - 1.0f);

    tank.SetBloom(effective_permission);
    float diffusion_amount =
        base_diffusion + (effective_permission - 1.0f) * 0.06f;
    diffusion_amount = DspClamp(diffusion_amount, 0.65f, 0.80f);
    diffusion.SetAmount(diffusion_amount);
    const float exc_scale = 0.7f + 0.3f * effective_permission;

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
        float injection_scale =
            1.0f + (effective_permission - 1.0f) * 0.7f;
        if(injection_scale < 0.5f)
            injection_scale = 0.5f;
        float x_in =
            (diff + exc * exciter_mix * exc_scale) * injection_scale;
        float tank_out = tank.Process(x_in);

        float wet = pre + tone.Process(tank_out);

        wet_ramp_target = reverb_enabled ? 1.0f : 0.0f;
        wet_ramp += wet_ramp_alpha * (wet_ramp_target - wet_ramp);
        wet *= wet_ramp;

        const float dry = inL;
        float mixed = dry * (1.0f - mix_01) + wet * mix_01;
        mixed *= output_trim;
        mixed = DspClamp(mixed, -1.0f, 1.0f);

        out[0][i] = mixed;
        out[1][i] = mixed;

    }
}

int main(void)
{
    hw.Configure();
    hw.Init();
    // Start logging for println tuning (remove later)
    //hw.StartLog();
    //
    float sr = hw.AudioSampleRate();
    float block_rate = hw.AudioCallbackRate();

    adc_cfg[0].InitSingle(A0);
    adc_cfg[1].InitSingle(A1);
    adc_cfg[2].InitSingle(A2);
    hw.adc.Init(adc_cfg, 3);
    hw.adc.Start();

    mix_ctrl.Init(hw.adc.GetPtr(0), block_rate, false);
    bloom_ctrl.Init(hw.adc.GetPtr(1), block_rate, false);
    pred_ctrl.Init(hw.adc.GetPtr(2), block_rate, false);

    mix_ctrl.SetCoeff(0.02f);
    bloom_ctrl.SetCoeff(0.02f);
    pred_ctrl.SetCoeff(0.02f);

    mix_param.Init(mix_ctrl, 0.0f, 1.0f, Parameter::LINEAR);
    bloom_param.Init(bloom_ctrl, 0.0f, 1.0f, Parameter::LINEAR);
    pred_param.Init(pred_ctrl, 0.0f, 1.0f, Parameter::LINEAR);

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

    while(1) {
    }
}
