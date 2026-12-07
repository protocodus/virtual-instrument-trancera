// Transport from the 88.2 kHz model to the host rate. Not hardware.
#pragma once

#include "Core.h"
#include "ProtocodusDSP/Oversampling/RateBridge.h"

#include <array>
#include <cstddef>

namespace trancera
{
class Resampler
{
public:
    void prepare (double hostRate) noexcept
    {
        inner_.Prepare (kEngineRate, hostRate, 9.5, 40000.0);
    }

    void reset() noexcept { inner_.Reset(); }
    void resetHistoryOnly() noexcept { inner_.ResetHistoryOnly(); }
    bool isPassthrough() const noexcept { return inner_.IsPassthrough(); }

    int ticksNeededForFrames (int frames) const noexcept
    {
        return inner_.TicksNeededForFrames (frames);
    }

    int advanceIdle (int frames) noexcept
    {
        return inner_.AdvanceIdle (frames);
    }

    template <class Source>
    Stereo process (Source&& source) noexcept
    {
        float outL = 0.0f, outR = 0.0f;
        inner_.Process ([&] (double& l, double& r) noexcept {
            const Stereo s = source();
            l = s.l;
            r = s.r;
        }, outL, outR);
        return { static_cast<double> (outL), static_cast<double> (outR) };
    }

    void processBlockFromTicks (const Stereo* ticks, float* outL, float* outR, int frames, double gain) noexcept
    {
        if (frames <= 0)
            return;
        if (inner_.IsPassthrough())
        {
            const float g = static_cast<float> (gain);
            for (int f = 0; f < frames; ++f)
            {
                outL[f] = g * static_cast<float> (ticks[f].l);
                outR[f] = g * static_cast<float> (ticks[f].r);
            }
            return;
        }
        constexpr int kMaxTickBatch = 256;
        int tickOffset = 0;
        int frameOffset = 0;
        while (frameOffset < frames)
        {
            int chunk = frames - frameOffset;
            int needed = inner_.TicksNeededForFrames (chunk);
            while (needed > kMaxTickBatch && chunk > 1)
            {
                chunk >>= 1;
                needed = inner_.TicksNeededForFrames (chunk);
            }
            std::array<float, kMaxTickBatch> tickL {};
            std::array<float, kMaxTickBatch> tickR {};
            for (int i = 0; i < needed; ++i)
            {
                tickL[static_cast<std::size_t> (i)] = static_cast<float> (ticks[tickOffset + i].l);
                tickR[static_cast<std::size_t> (i)] = static_cast<float> (ticks[tickOffset + i].r);
            }
            inner_.ProcessBlockFromTicks (tickL.data(), tickR.data(),
                                          outL + frameOffset, outR + frameOffset,
                                          chunk, static_cast<float> (gain));
            tickOffset += needed;
            frameOffset += chunk;
        }
    }

private:
    protocodus::dsp::oversampling::WindowedSincResampler<128, 512> inner_;
};
} // namespace trancera
