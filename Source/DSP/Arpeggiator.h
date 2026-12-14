// Header-only tempo-synced arpeggiator running at the canonical 88.2 kHz rate,
// backed by ProtocodusDSP/Control/Arpeggiator.h.
#pragma once

#include "Core.h"
#include "TranceraPatch.h"
#include "ProtocodusDSP/Control/Arpeggiator.h"

#include <cstdint>

namespace trancera
{
class Arpeggiator
{
public:
    using Event = protocodus::dsp::control::ArpEvent;

    Arpeggiator() noexcept
    {
        inner_.Prepare (kEngineRate);
    }

    void reset (std::uint32_t seed) noexcept
    {
        inner_.Prepare (kEngineRate);
        inner_.Reset (seed);
    }

    void clear() noexcept { inner_.Clear(); }
    void setTempo (double bpm) noexcept { inner_.SetTempo (bpm); }

    void configure (const ArpParams& params, bool sustainDown) noexcept
    {
        static_assert (static_cast<std::uint8_t> (ArpMode::Up) == static_cast<std::uint8_t> (protocodus::dsp::control::ArpMode::Up));
        static_assert (static_cast<std::uint8_t> (ArpMode::Down) == static_cast<std::uint8_t> (protocodus::dsp::control::ArpMode::Down));
        static_assert (static_cast<std::uint8_t> (ArpMode::UpDown) == static_cast<std::uint8_t> (protocodus::dsp::control::ArpMode::UpDown));
        static_assert (static_cast<std::uint8_t> (ArpMode::Random) == static_cast<std::uint8_t> (protocodus::dsp::control::ArpMode::Random));
        static_assert (static_cast<std::uint8_t> (ArpMode::AsPlayed) == static_cast<std::uint8_t> (protocodus::dsp::control::ArpMode::Played));

        protocodus::dsp::control::ArpParams shared {};
        shared.on = params.on;
        shared.mode = static_cast<protocodus::dsp::control::ArpMode> (params.mode);
        shared.range = params.range;
        shared.rate = params.rate;
        shared.gate = params.gate;
        shared.hold = params.hold;
        inner_.Configure (shared, sustainDown);
    }

    void noteOn (int note, int velocity, bool sustainDown) noexcept { inner_.NoteOn (note, velocity, sustainDown); }
    void noteOff (int note, bool sustainDown) noexcept { inner_.NoteOff (note, sustainDown); }
    void setSustain (bool down) noexcept { inner_.SetSustain (down); }
    void seedHeld (int note, int velocity) noexcept { inner_.SeedHeld (note, velocity); }

    // Release latched Hold notes without dropping physically held or sustained keys (e.g., on DAW transport stop).
    [[nodiscard]] int releaseHold() noexcept { return inner_.ReleaseHold(); }

    [[nodiscard]] int count() const noexcept { return inner_.Count(); }
    [[nodiscard]] bool active() const noexcept { return inner_.Active(); }
    [[nodiscard]] int playingNote() const noexcept { return inner_.PlayingNote(); }
    void clearPlayingNote() noexcept { inner_.ClearPlayingNote(); }
    [[nodiscard]] int ticksUntilEvent() const noexcept { return inner_.TicksUntilEvent(); }

    Event advance (int ticks) noexcept { return inner_.Advance (ticks); }

private:
    protocodus::dsp::control::Arpeggiator inner_ {};
};
} // namespace trancera
