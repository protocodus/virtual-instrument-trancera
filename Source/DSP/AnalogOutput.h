// The analogue path from DAC to line jack, solved from the schematic. Left
// out: pot loading, mute transistors, ferrites, the 100R/100p RF filter.
//
// Roland JP-8000 Service Notes, January 1997 (70559865):
//   https://archive.org/details/roland_JP-8000_SERVICE_NOTES
//   p.23 DAC: IC20 uPD63200GS, 18/16SEL high (18 bit). C95 10u / R36 100k,
//        then IC22A: R39 5.6k, R38 47k || C107 100p, C109 10u / R42 100k.
//   p.27 panel B: volume VR10, R34 47k / R35 22k, C28 marked 10000p, IC6A
//        as a follower.
//   p.30 jack board: C34 10u / R48 100k, then IC4A as a Sallen-Key filter
//        R47 10k, R45 10k, C26 470p to the output, C30 680p to ground. Its
//        gain leg is R43 47k against R41 100k || (R38 100k + C24 22n), a
//        bass shelf. C22 10u / R32 100k, R40 1.5k + R37 680, C33 1000p.
// Roland JP-8080 Service Notes, July 1998, pp.19, 21 and 27 repeat that
// network, except the volume follower, which is C601 10u / R601 100k with no
// shunt capacitor.
//
// So there are two nodes to choose from. As printed, the keyboard has a pole
// at 1.06 kHz in the main output (-19.5 dB at 10 kHz), which cannot be the
// whole story unless the DSP pre-emphasises or the marking is wrong. The
// rack shows the same DSP, DAC and jack stage flat, and recordings of both
// instruments fit it and not the printed pole. Rack is the default
// (Docs/research/hardware-ab-2026-11-22.md).
//
// Small signal, ideal op-amps, high-impedance load. Gains are normalised to
// unity at 1 kHz on the rack node. AnalogColor adds the DAC's truncation and
// ladder error and the op-amp's soft limit (on by default); no noise is added.
// setDacEnabled(false) bypasses the entire DAC + analogue circuit cleanly at
// constant LinearPhaseDownsampler8x latency (direct 24-bit DSP output, like JE-8086).
#pragma once

#include "Core.h"
#include "ProtocodusDSP/Circuits/DacQuantizer.h"
#include "ProtocodusDSP/Filters/AnalogFilter.h"
#include "ProtocodusDSP/Filters/DelayLine.h"
#include "ProtocodusDSP/Filters/OnePole.h"
#include "ProtocodusDSP/Math/Complex.h"
#include "ProtocodusDSP/Oversampling/LinearPhaseHalfband.h"

#include <array>

namespace trancera
{
// Digital is the DAC word itself, for comparing with an emulator's output.
enum class OutputNode : std::uint8_t { Rack, KeyboardAsPrinted, Digital };

// The DAC's and the op-amps' own colour, on top of the linear circuit: the
// DSP's word truncated rather than rounded into the 18-bit DAC, the R-2R
// ladder's bit-weight error (deterministic, zero at code 0 and zero mean), and
// the jack stage's op-amp rounding off peaks as they near its rail. No
// noise is added. Off, the stage is the ideal small-signal circuit above.
// [inferred] The headroom (1.35 x DAC full scale, from ~1.5 V of swing above a
// ~2.8 V peak DAC output) and the ladder error (0.75 LSB peak) are typical
// figures, not measured on a unit.
struct AnalogColor
{
    bool on { true };
    double opAmpHeadroom { 1.35 }; // relative to DAC full scale at the jack (1 kHz unity)
    double dacDnlLsb { 0.75 };     // peak bit-weight error of the upper 8 bits, 18-bit LSBs
};

class AnalogOutput
{
public:
    AnalogOutput() noexcept { setColor (color_); }

    void setColor (const AnalogColor& color) noexcept
    {
        color_ = color;
        rail_ = color_.opAmpHeadroom;
        knee_ = 0.75 * rail_;
        if (color.dacDnlLsb != builtDnlLsb_)
        {
            ladderL_.Build (0x54524E43u, color.dacDnlLsb);
            ladderR_.Build (0x54524E44u, color.dacDnlLsb);
            builtDnlLsb_ = color.dacDnlLsb;
        }
        colorTarget_ = color_.on ? 256 : 0;
        if (! hasRendered_)
            colorMix_ = colorTarget_;
    }
    const AnalogColor& color() const noexcept { return color_; }

    // Enables or bypasses the full DAC + analogue circuit while keeping host latency constant.
    void setDacEnabled (bool on) noexcept
    {
        dacEnabled_ = on;
        dacTarget_ = on ? 256 : 0;
        if (! hasRendered_)
        {
            dacMix_ = dacTarget_;
            dacWarmup_ = 0;
            analogWarm_ = on;
            return;
        }
        if (on)
        {
            if (dacMix_ == 0 && ! analogWarm_ && dacWarmup_ == 0)
            {
                resetAnalogState();
                dacWarmup_ = kAnalogWarmupSamples;
            }
        }
        else if (dacMix_ == 0)
        {
            dacWarmup_ = 0;
            analogWarm_ = false;
        }
    }
    [[nodiscard]] bool dacEnabled() const noexcept { return dacEnabled_; }

    void prepare (OutputNode node) noexcept
    {
        node_ = node;
        auto designFirstOrder = [] (protocodus::dsp::filters::OnePoleSectionPair& dst,
                                    double b0s, double b1s, double a1s, double rate) noexcept
        {
            protocodus::dsp::filters::AnalogFilter<1> f;
            f.Design ({ b0s, b1s }, { 1.0, a1s }, rate, 0.0);
            protocodus::dsp::filters::OnePoleSection sec;
            sec.SetCoefficients (f.Numerator()[0], f.Numerator()[1], f.Denominator()[0]);
            dst.SetCoefficients (sec);
        };
        designFirstOrder (buffer_, 1.0, bufferZero, bufferTau, 8.0 * kEngineRate);
        designFirstOrder (jack_, 1.0, 0.0, jackTau, 8.0 * kEngineRate);
        designFirstOrder (panel_, 1.0, 0.0, panelTau, 8.0 * kEngineRate);

        protocodus::dsp::filters::AnalogFilter<3> skDesign;
        skDesign.Design ({ n0, n1, 0.0, 0.0 }, { 1.0, d1, d2, d3 }, 8.0 * kEngineRate, 0.0);
        a_ = skDesign.Denominator();
        b_ = skDesign.Numerator();
        normalise_ = 1.0 / protocodus::dsp::math::Abs (filters (OutputNode::Rack, 1000.0));
        for (std::size_t i = 0; i < b_.size(); ++i)
            bNorm_[i] = b_[i] * normalise_;

        for (auto& stage : coupling_)
            designFirstOrder (stage, 0.0, couplingTau, couplingTau, kEngineRate);
        reset();
    }

    void reset() noexcept
    {
        resetAnalogState();
        digitalDelay_.Clear();
        colorMix_ = colorTarget_;
        dacMix_ = dacTarget_;
        dacWarmup_ = 0;
        analogWarm_ = dacEnabled_;
        hasRendered_ = false;
    }

    // One 88.2 kHz DAC word in, the jack voltage (or delayed digital word) out at 88.2 kHz.
    Stereo process (Stereo word) noexcept
    {
        hasRendered_ = true;
        if (node_ == OutputNode::Digital)
        {
            if (colorMix_ != colorTarget_)
            {
                colorMix_ += colorTarget_ > colorMix_ ? 1 : -1;
                const double a = static_cast<double> (colorMix_) / 256.0;
                const double cleanL = convertClean (word.l), colorL = convertColored (word.l, ladderL_);
                const double cleanR = convertClean (word.r), colorR = convertColored (word.r, ladderR_);
                return { cleanL + a * (colorL - cleanL), cleanR + a * (colorR - cleanR) };
            }
            return { convert (word.l, ladderL_), convert (word.r, ladderR_) };
        }
        return processDacSample (Double2::Of (word.l, word.r), [&] () noexcept {
            if (colorMix_ != colorTarget_)
            {
                colorMix_ += colorTarget_ > colorMix_ ? 1 : -1;
                const double a = static_cast<double> (colorMix_) / 256.0;
                const double cleanL = convertClean (word.l), colorL = convertColored (word.l, ladderL_);
                const double cleanR = convertClean (word.r), colorR = convertColored (word.r, ladderR_);
                const Double2 v = Double2::Of (cleanL + a * (colorL - cleanL), cleanR + a * (colorR - cleanR));
                return node_ == OutputNode::KeyboardAsPrinted ? runAnalogSampleFade<true> (v, a)
                                                              : runAnalogSampleFade<false> (v, a);
            }
            return finishAnalog (Double2::Of (convert (word.l, ladderL_), convert (word.r, ladderR_)));
        });
    }

    Stereo processQ23 (StereoQ23 word) noexcept
    {
        hasRendered_ = true;
        if (node_ == OutputNode::Digital)
        {
            if (colorMix_ != colorTarget_)
            {
                colorMix_ += colorTarget_ > colorMix_ ? 1 : -1;
                const double a = static_cast<double> (colorMix_) / 256.0;
                const double cleanL = convertCleanQ23 (word.l), colorL = convertColoredQ23 (word.l, ladderL_);
                const double cleanR = convertCleanQ23 (word.r), colorR = convertColoredQ23 (word.r, ladderR_);
                return { cleanL + a * (colorL - cleanL), cleanR + a * (colorR - cleanR) };
            }
            return { convertQ23 (word.l, ladderL_), convertQ23 (word.r, ladderR_) };
        }
        return processDacSample (Double2::Of (fromQ23 (word.l), fromQ23 (word.r)), [&] () noexcept {
            if (colorMix_ != colorTarget_)
            {
                colorMix_ += colorTarget_ > colorMix_ ? 1 : -1;
                const double a = static_cast<double> (colorMix_) / 256.0;
                const double cleanL = convertCleanQ23 (word.l), colorL = convertColoredQ23 (word.l, ladderL_);
                const double cleanR = convertCleanQ23 (word.r), colorR = convertColoredQ23 (word.r, ladderR_);
                const Double2 v = Double2::Of (cleanL + a * (colorL - cleanL), cleanR + a * (colorR - cleanR));
                return node_ == OutputNode::KeyboardAsPrinted ? runAnalogSampleFade<true> (v, a)
                                                              : runAnalogSampleFade<false> (v, a);
            }
            return finishAnalog (Double2::Of (convertQ23 (word.l, ladderL_), convertQ23 (word.r, ladderR_)));
        });
    }

    void processBlockQ23 (const StereoQ23* in, Stereo* out, int n) noexcept
    {
        hasRendered_ = true;
        int i = 0;
        while (i < n && (dacWarmup_ > 0 || dacMix_ != dacTarget_ || colorMix_ != colorTarget_))
        {
            out[i] = processQ23 (in[i]);
            ++i;
        }
        if (i >= n)
            return;
        if (node_ == OutputNode::Digital)
        {
            for (; i < n; ++i)
                out[i] = { convertQ23 (in[i].l, ladderL_), convertQ23 (in[i].r, ladderR_) };
            return;
        }
        if (dacMix_ == 0)
        {
            analogWarm_ = false;
            for (; i < n; ++i)
            {
                const Double2 delayedRaw = pushDigitalDelay (Double2::Of (fromQ23 (in[i].l), fromQ23 (in[i].r)));
                out[i] = { delayedRaw[0], delayedRaw[1] };
            }
            return;
        }
        analogWarm_ = true;
        for (int k = i; k < n; ++k)
            (void) pushDigitalDelay (Double2::Of (fromQ23 (in[k].l), fromQ23 (in[k].r)));
        const bool hasPanel = node_ == OutputNode::KeyboardAsPrinted;
        const bool hasRail = color_.on && rail_ > 0.0;
        if (! hasPanel && hasRail)
            processAnalogBlock<false, true> (in + i, out + i, n - i);
        else if (! hasPanel && ! hasRail)
            processAnalogBlock<false, false> (in + i, out + i, n - i);
        else if (hasPanel && hasRail)
            processAnalogBlock<true, true> (in + i, out + i, n - i);
        else
            processAnalogBlock<true, false> (in + i, out + i, n - i);
    }

    // Continuous-time response, without the DAC's sample-and-hold droop.
    static protocodus::dsp::math::Complex response (OutputNode node, double hz) noexcept
    {
        const protocodus::dsp::math::Complex s (0.0, kTwoPi * hz);
        const auto hp = s * couplingTau / (1.0 + s * couplingTau);
        return hp * hp * hp * hp * filters (node, hz) / protocodus::dsp::math::Abs (filters (OutputNode::Rack, 1000.0));
    }

private:
    static constexpr double bufferTau = 47000.0 * 100.0e-12;
    static constexpr double bufferZero = bufferTau / (1.0 + 47000.0 / 5600.0);
    static constexpr double jackTau = (1500.0 + 680.0) * 1000.0e-12;
    static constexpr double panelTau = 47000.0 * 22000.0 / (47000.0 + 22000.0) * 10000.0e-12;
    static constexpr double couplingTau = 10.0e-6 * 100000.0; // four in series

    // Sallen-Key with gain K(s) = (n0 + n1 s) / (1 + shelf s), from nodal
    // analysis of R47, R45, C26, C30, R43, R41, R38 and C24.
    static constexpr double r1 = 10000.0, r2 = 10000.0, cFeedback = 470.0e-12, cGround = 680.0e-12;
    static constexpr double legRatio = 100000.0 / 47000.0, legTau = 100000.0 * 0.022e-6;
    static constexpr double n0 = 1.0 + legRatio, n1 = legTau * (2.0 + legRatio);
    static constexpr double shelf = 2.0 * legTau;
    static constexpr double p1 = cGround * (r1 + r2) + cFeedback * r1;
    static constexpr double p2 = r1 * r2 * cFeedback * cGround;
    static constexpr double d1 = shelf + p1 - cFeedback * r1 * n0;
    static constexpr double d2 = p2 + shelf * p1 - cFeedback * r1 * n1;
    static constexpr double d3 = shelf * p2;

    static protocodus::dsp::math::Complex filters (OutputNode node, double hz) noexcept
    {
        const protocodus::dsp::math::Complex s (0.0, kTwoPi * hz);
        auto h = (1.0 + s * bufferZero) / (1.0 + s * bufferTau) / (1.0 + s * jackTau)
                 * (n0 + s * n1) / (1.0 + s * (d1 + s * (d2 + s * d3)));
        if (node == OutputNode::KeyboardAsPrinted)
            h /= 1.0 + s * panelTau;
        return h;
    }

    struct StageCoeffs
    {
        double bB0, bB1, bA1;
        double jB0, jB1, jA1;
        double pB0, pB1, pA1;
        double skB0, skB1, skB2, skB3;
        double skA0, skA1, skA2;
        double rail, knee;
    };

    StageCoeffs loadStageCoeffs() const noexcept
    {
        return {
            buffer_.b0[0], buffer_.b1[0], buffer_.a1[0],
            jack_.b0[0], jack_.b1[0], jack_.a1[0],
            panel_.b0[0], panel_.b1[0], panel_.a1[0],
            bNorm_[0], bNorm_[1], bNorm_[2], bNorm_[3],
            a_[0], a_[1], a_[2],
            rail_, knee_
        };
    }

    static TRANCERA_FORCE_INLINE Double2 mulAddScalar (Double2 addend, double k, Double2 x) noexcept
    {
        return protocodus::dsp::math::MulAdd (addend, Double2::Splat (k), x);
    }

    static TRANCERA_FORCE_INLINE Double2 mulSubScalar (Double2 minuend, double k, Double2 x) noexcept
    {
        return protocodus::dsp::math::MulSub (minuend, Double2::Splat (k), x);
    }

    template <bool HasPanel, bool HasRail, bool HasFade = false>
    TRANCERA_FORCE_INLINE Double2 stepAnalog8x (Double2 x, const StageCoeffs& c,
                                                Double2& bz, Double2& jz, Double2& pz,
                                                Double2& z0, Double2& z1, Double2& z2,
                                                double colorAlpha = 1.0) noexcept
    {
        const Double2 bufPre0 = c.bB0 * x;
        const Double2 bufPre1 = c.bB1 * x;
        const Double2 bufSum = bufPre0 + bufPre1;
        Double2 xb = Double2::Splat (0.0);

        Double2 outerResults[2] {};
    #if defined(__clang__)
    #pragma unroll
    #endif
        for (int i = 0; i < 2; ++i)
        {
            Double2 middleResults[2] {};
        #if defined(__clang__)
        #pragma unroll
        #endif
            for (int j = 0; j < 2; ++j)
            {
                Double2 sub[2] {};
            #if defined(__clang__)
            #pragma unroll
            #endif
                for (int k = 0; k < 2; ++k)
                {
                    xb = (i == 0 && j == 0 && k == 0) ? (bufPre0 + bz)
                                                      : mulSubScalar (bufSum, c.bA1, xb);
                    Double2 xs = mulAddScalar (jz, c.jB0, xb);
                    jz = mulSubScalar (c.jB1 * xb, c.jA1, xs);
                    if constexpr (HasPanel)
                    {
                        const Double2 xp = mulAddScalar (pz, c.pB0, xs);
                        pz = mulSubScalar (c.pB1 * xs, c.pA1, xp);
                        xs = xp;
                    }
                    const Double2 y = mulAddScalar (z0, c.skB0, xs);
                    z0 = mulSubScalar (mulAddScalar (z1, c.skB1, xs), c.skA0, y);
                    z1 = mulSubScalar (mulAddScalar (z2, c.skB2, xs), c.skA1, y);
                    z2 = mulSubScalar (c.skB3 * xs, c.skA2, y);
                    if constexpr (HasRail)
                    {
                        if (protocodus::dsp::math::Abs (y[0]) <= c.knee && protocodus::dsp::math::Abs (y[1]) <= c.knee)
                        {
                            sub[k] = y;
                        }
                        else
                        {
                            const Double2 swung = Double2::Of (swing (y[0], c.rail), swing (y[1], c.rail));
                            if constexpr (HasFade)
                                sub[k] = y + colorAlpha * (swung - y);
                            else
                                sub[k] = swung;
                        }
                    }
                    else
                    {
                        sub[k] = y;
                    }
                }
                middleResults[j] = down_.DownsampleInner (sub[0], sub[1]);
            }
            outerResults[i] = down_.DownsampleMiddle (middleResults[0], middleResults[1]);
        }
        bz = mulSubScalar (bufPre1, c.bA1, xb);
        return down_.DownsampleOuter (outerResults[0], outerResults[1]);
    }

    template <bool HasPanel, bool HasRail, bool HasFade = false>
    Stereo runAnalogSample (Double2 v, double colorAlpha = 1.0) noexcept
    {
        Double2 x = v;
        for (auto& stage : coupling_)
            x = stage.ProcessNoFlush (x);
        const StageCoeffs c = loadStageCoeffs();
        Double2 bz = buffer_.z1, jz = jack_.z1, pz = panel_.z1;
        Double2 z0 = z_[0], z1 = z_[1], z2 = z_[2];
        const Double2 out = stepAnalog8x<HasPanel, HasRail, HasFade> (x, c, bz, jz, pz, z0, z1, z2, colorAlpha);
        buffer_.z1 = bz;
        jack_.z1 = jz;
        if constexpr (HasPanel)
            panel_.z1 = pz;
        else
            (void) pz;
        z_[0] = z0; z_[1] = z1; z_[2] = z2;
        return { out[0], out[1] };
    }

    template <bool HasPanel>
    Stereo runAnalogSampleFade (Double2 v, double colorAlpha) noexcept
    {
        if (rail_ > 0.0)
            return runAnalogSample<HasPanel, true, true> (v, colorAlpha);
        return runAnalogSample<HasPanel, false, false> (v, 0.0);
    }

    template <bool HasPanel, bool HasRail>
    void processAnalogBlock (const StereoQ23* in, Stereo* out, int n) noexcept
    {
        const Double2 cB0 = coupling_[0].b0, cB1 = coupling_[0].b1, cA1 = coupling_[0].a1;
        Double2 cz0 = coupling_[0].z1, cz1 = coupling_[1].z1, cz2 = coupling_[2].z1, cz3 = coupling_[3].z1;

        const StageCoeffs c = loadStageCoeffs();
        Double2 bz = buffer_.z1, jz = jack_.z1, pz = panel_.z1;
        Double2 z0 = z_[0], z1 = z_[1], z2 = z_[2];

        auto stepCoupling = [cB0, cB1, cA1] (Double2 inVal, Double2& cz) noexcept -> Double2
        {
            const Double2 outVal = protocodus::dsp::math::MulAdd (cz, cB0, inVal);
            cz = protocodus::dsp::math::MulSub (cB1 * inVal, cA1, outVal);
            return outVal;
        };

        for (int idx = 0; idx < n; ++idx)
        {
            const Double2 word = Double2::Of (convertQ23 (in[idx].l, ladderL_), convertQ23 (in[idx].r, ladderR_));
            Double2 x = stepCoupling (word, cz0);
            x = stepCoupling (x, cz1);
            x = stepCoupling (x, cz2);
            x = stepCoupling (x, cz3);
            const Double2 yOut = stepAnalog8x<HasPanel, HasRail> (x, c, bz, jz, pz, z0, z1, z2);
            out[idx] = { yOut[0], yOut[1] };
        }

        coupling_[0].z1 = cz0; coupling_[1].z1 = cz1; coupling_[2].z1 = cz2; coupling_[3].z1 = cz3;
        buffer_.z1 = bz;
        jack_.z1 = jz;
        if constexpr (HasPanel)
            panel_.z1 = pz;
        else
            (void) pz;
        z_[0] = z0; z_[1] = z1; z_[2] = z2;
    }

    Stereo finishAnalog (Double2 x) noexcept
    {
        if (node_ == OutputNode::Digital)
            return { x[0], x[1] };
        const bool hasPanel = node_ == OutputNode::KeyboardAsPrinted;
        const bool hasRail = color_.on && rail_ > 0.0;
        if (! hasPanel && hasRail)
            return runAnalogSample<false, true> (x);
        if (! hasPanel && ! hasRail)
            return runAnalogSample<false, false> (x);
        if (hasPanel && hasRail)
            return runAnalogSample<true, true> (x);
        return runAnalogSample<true, false> (x);
    }

    using R2rLadder = protocodus::dsp::circuits::R2rLadderTable;

    static double convertClean (double x) noexcept
    {
        return protocodus::dsp::circuits::ConvertDacClean18 (x);
    }

    static double convertColored (double x, const R2rLadder& ladder) noexcept
    {
        return protocodus::dsp::circuits::ConvertDacColored18 (x, ladder);
    }

    double convert (double x, const R2rLadder& ladder) const noexcept
    {
        if (! color_.on || node_ == OutputNode::Digital)
            return convertClean (x);
        return convertColored (x, ladder);
    }

    static double convertCleanQ23 (Q23 w) noexcept
    {
        return protocodus::dsp::circuits::ConvertDacCleanQ23To18 (w);
    }

    static double convertColoredQ23 (Q23 w, const R2rLadder& ladder) noexcept
    {
        return protocodus::dsp::circuits::ConvertDacColoredQ23To18 (w, ladder);
    }

    double convertQ23 (Q23 w, const R2rLadder& ladder) const noexcept
    {
        if (! color_.on || node_ == OutputNode::Digital)
            return convertCleanQ23 (w);
        return convertColoredQ23 (w, ladder);
    }

    static double swing (double u, double rail) noexcept
    {
        const double knee = 0.75 * rail, a = protocodus::dsp::math::Abs (u);
        if (a <= knee)
            return u;
        const double span = rail - knee;
        return protocodus::dsp::math::Copysign (knee + span * softClip ((a - knee) / span), u);
    }

    void resetAnalogState() noexcept
    {
        down_.Reset();
        buffer_.Reset();
        jack_.Reset();
        panel_.Reset();
        z_.fill (Double2::Splat (0.0));
        for (auto& stage : coupling_)
            stage.Reset();
    }

    TRANCERA_FORCE_INLINE Double2 pushDigitalDelay (Double2 raw) noexcept
    {
        digitalDelay_.Write (raw);
        return digitalDelay_.ReadTap (kDigitalDelaySamples);
    }

    template <class StepAnalog>
    Stereo processDacSample (Double2 raw, StepAnalog&& stepAnalog) noexcept
    {
        const Double2 delayedRaw = pushDigitalDelay (raw);
        if (dacWarmup_ > 0)
        {
            (void) stepAnalog();
            --dacWarmup_;
            if (dacWarmup_ == 0)
                analogWarm_ = true;
            return { delayedRaw[0], delayedRaw[1] };
        }
        if (dacMix_ == 0 && dacTarget_ == 0)
        {
            analogWarm_ = false;
            return { delayedRaw[0], delayedRaw[1] };
        }
        const Stereo yAnalog = stepAnalog();
        if (dacMix_ != dacTarget_)
        {
            dacMix_ += dacTarget_ > dacMix_ ? 1 : -1;
            if (dacMix_ == 0)
                analogWarm_ = false;
            const double m = static_cast<double> (dacMix_) / 256.0;
            return {
                delayedRaw[0] + m * (yAnalog.l - delayedRaw[0]),
                delayedRaw[1] + m * (yAnalog.r - delayedRaw[1])
            };
        }
        analogWarm_ = true;
        return yAnalog;
    }

    static constexpr std::size_t kDigitalDelaySize = 64;
    static constexpr std::size_t kDigitalDelaySamples = protocodus::dsp::oversampling::LinearPhaseDownsampler8x<Double2>::kLatencySamples;
    static constexpr int kAnalogWarmupSamples = 68;

    protocodus::dsp::oversampling::LinearPhaseDownsampler8x<Double2> down_;
    protocodus::dsp::filters::OnePoleSectionPair buffer_ {}, jack_ {}, panel_ {};
    OutputNode node_ { OutputNode::Rack };
    std::array<double, 3> a_ {};
    std::array<double, 4> b_ { 1.0, 0.0, 0.0, 0.0 }, bNorm_ { 1.0, 0.0, 0.0, 0.0 };
    std::array<Double2, 3> z_ {};
    std::array<protocodus::dsp::filters::OnePoleSectionPair, 4> coupling_ {};
    protocodus::dsp::filters::DelayLine<Double2, kDigitalDelaySize> digitalDelay_ {};
    double normalise_ { 1.0 };
    AnalogColor color_;
    double builtDnlLsb_ { -1.0 };
    int colorMix_ { 256 }, colorTarget_ { 256 };
    bool dacEnabled_ { true }, analogWarm_ { true };
    int dacMix_ { 256 }, dacTarget_ { 256 }, dacWarmup_ { 0 };
    bool hasRendered_ { false };
    double rail_ { 1.35 }, knee_ { 0.75 * 1.35 };
    R2rLadder ladderL_ {}, ladderR_ {};
};
} // namespace trancera
