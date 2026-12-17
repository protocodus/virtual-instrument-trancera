// U4 parameter-extremes matrix and U11 parameter reach for Trancera's engine,
// through the shared portfolio matrix (Tests/ParameterMatrix.h is a
// byte-identical copy of the master; change it in reason-rack-extensions).
// The device drives Engine through TranceraControls.h's normalised control table.

#include "TranceraControls.h"
#include "TranceraEngine.h"
#include "ParameterMatrix.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

namespace
{
using namespace trancera;
using protocodus::matrix::Case;
using protocodus::matrix::Event;
using protocodus::matrix::Limits;
using protocodus::matrix::Parameter;
using protocodus::matrix::Reach;
using protocodus::matrix::ReachRule;

float Normalised (int index, int value)
{
    const ControlInfo& c = kControls[static_cast<std::size_t> (index)];
    const int clamped = std::clamp (value, c.min, c.max);
    return static_cast<float> (clamped - c.min) / static_cast<float> (c.max - c.min);
}

int Denormalised (int index, float norm)
{
    const ControlInfo& c = kControls[static_cast<std::size_t> (index)];
    const double t = std::clamp (static_cast<double> (norm), 0.0, 1.0);
    return std::clamp (c.min + static_cast<int> (std::lround (t * static_cast<double> (c.max - c.min))), c.min, c.max);
}

class TranceraDevice final : public protocodus::matrix::Device
{
public:
    TranceraDevice() : engine_ (std::make_unique<Engine>())
    {
        for (int i = 0; i < kControlCount; ++i)
            values_[static_cast<std::size_t> (i)] = Normalised (i, kControls[static_cast<std::size_t> (i)].initial);
    }

    std::vector<Parameter> Parameters() const override
    {
        std::vector<Parameter> list;
        list.reserve (kControlCount);
        for (int i = 0; i < kControlCount; ++i)
        {
            const ControlInfo& c = kControls[static_cast<std::size_t> (i)];
            list.push_back ({ c.id, c.steps, Normalised (i, c.initial) });
        }
        return list;
    }

    int PresetCount() const override { return 0; }

    void Prepare (double sampleRate, int) override
    {
        engine_->prepare (sampleRate);
        Apply();
        engine_->reset();
    }

    void LoadPreset (int) override {}

    float GetParameter (std::size_t index) const override { return values_[index]; }

    void SetParameter (std::size_t index, float normalised) override
    {
        values_[index] = normalised;
        Apply();
    }

    void Process (float* left, float* right, int frames, const Event* events, int eventCount) override
    {
        int done = 0;
        for (int e = 0; e < eventCount; ++e)
        {
            if (events[e].offset > done)
            {
                engine_->render (left + done, right + done, events[e].offset - done);
                done = events[e].offset;
            }
            const auto* b = events[e].bytes;
            const int sz = events[e].size;
            if (sz >= 1)
            {
                const int status = b[0] & 0xF0;
                if (status == 0x90 && sz >= 3)
                {
                    if (b[2] == 0)
                        engine_->noteOff (b[1]);
                    else
                        engine_->noteOn (b[1], b[2]);
                }
                else if (status == 0x80 && sz >= 2)
                {
                    engine_->noteOff (b[1]);
                }
                else if (status == 0xB0 && sz >= 3)
                {
                    if (b[1] == 1)
                        engine_->modWheel (b[2] / 127.0);
                    else if (b[1] == 64)
                        engine_->sustain (b[2] >= 64);
                    else if (b[1] == 123 || b[1] == 120)
                        engine_->allNotesOff();
                }
                else if (status == 0xD0 && sz >= 2)
                {
                    engine_->aftertouch (b[1] / 127.0);
                }
                else if (status == 0xE0 && sz >= 3)
                {
                    const int raw = (static_cast<int> (b[2]) << 7) | static_cast<int> (b[1]);
                    engine_->pitchBend ((raw - 8192) / 8192.0);
                }
            }
        }
        if (frames > done)
            engine_->render (left + done, right + done, frames - done);
    }

    std::vector<std::uint8_t> SaveState() override
    {
        std::vector<std::uint8_t> state (sizeof values_);
        std::memcpy (state.data(), values_.data(), sizeof values_);
        return state;
    }

    void RestoreState (const std::vector<std::uint8_t>& state) override
    {
        if (state.size() != sizeof values_)
            return;
        std::memcpy (values_.data(), state.data(), sizeof values_);
        Apply();
    }

    Limits LimitsFor (const Case& c) const override
    {
        Limits limits;
        // AnalogOutput soft-limits near 1.35x op-amp rail, and +12 dB Patch Gain
        // or extreme resonance/EQ can swing slightly higher through coupling caps.
        limits.ceiling = 2.0f;

        const Patch pVal = ToPatch (c.values);
        const Patch pBase = ToPatch (c.base);
        const bool holdTail = (pVal.arp.on && pVal.arp.hold) || (pBase.arp.on && pBase.arp.hold);
        const bool longDelay = (pVal.effects.delay > 0 && pVal.effects.feedback >= 115)
                               || (pBase.effects.delay > 0 && pBase.effects.feedback >= 115);
        const bool freezeChorus = (pVal.effects.chorus > 0
                                   && (pVal.effects.chorusType == ChorusType::Freeze1
                                       || pVal.effects.chorusType == ChorusType::Freeze2))
                                  || (pBase.effects.chorus > 0
                                      && (pBase.effects.chorusType == ChorusType::Freeze1
                                          || pBase.effects.chorusType == ChorusType::Freeze2));
        const int maxRelease = std::max (pVal.amp.release, pBase.amp.release);
        const bool anyDelay = pVal.effects.delay > 0 || pBase.effects.delay > 0;
        const bool slowAttack = pVal.amp.attack > 50;
        const bool arpRampedOff = pVal.arp.on && ! pBase.arp.on;
        limits.soundsWhileHeld = Sounds (pVal) && ! arpRampedOff;

        if (holdTail || longDelay || freezeChorus || maxRelease >= 96)
        {
            limits.releaseSeconds = -1.0;
            // If held window was during slow attack, arp ramp-off, level=0, or
            // before late delay echoes, heldPeak does not represent steady level.
            if (! limits.soundsWhileHeld || slowAttack || anyDelay)
                limits.silenceFloor = 1.0f;
        }
        else
        {
            const double rate = static_cast<double> (mapping::envRateTable[static_cast<std::size_t> (std::clamp (maxRelease, 0, 127))]);
            const double envSec = 566.0 / std::max (1.0, rate);
            const double delayMargin = anyDelay ? 4.0 : 0.5;
            const double capMargin = (pVal.effects.bass > 20 || pVal.effects.chorus > 64) ? 6.0 : 0.0;
            limits.releaseSeconds = std::max (2.0, envSec + delayMargin + capMargin);
        }

        return limits;
    }

    ReachRule ReachFor (std::size_t index, float value) const override
    {
        ReachRule rule;
        const auto with = [&] (std::initializer_list<std::pair<int, int>> settings)
        {
            for (const auto& s : settings)
                rule.with.push_back ({ static_cast<std::size_t> (s.first), Normalised (s.first, s.second) });
        };

        switch (static_cast<int> (index))
        {
            case kOsc1Ctrl1:
                // SuperSaw has ctrl1=0 audible, and value=127 changes detune; held notes follow.
                break;
            case kOsc1Ctrl2:
                // SuperSaw ctrl2 mixes side saws cleanly on held and new notes.
                break;
            case kOsc2Wave:
            case kOsc2Range:
            case kOsc2Fine:
                with ({ { kBalance, 0 } });
                break;
            case kOsc2Sync:
                // Sync requires OSC 2 audible and detuned from OSC 1.
                with ({ { kBalance, 0 }, { kOsc2Range, 7 } });
                break;
            case kOsc2Width:
                with ({ { kBalance, 0 }, { kOsc2Wave, 0 } });
                break;
            case kOsc2Pwm:
                with ({ { kBalance, 0 }, { kOsc2Wave, 0 }, { kLfo1Rate, 64 } });
                break;
            case kRing:
                // Ring mod outputs OSC 1 * OSC 2 on OSC 2's side of the balance mix.
                with ({ { kBalance, 0 }, { kOsc2Range, 7 } });
                break;
            case kXmod:
                // X-Mod frequency-modulates OSC 1 on pitched waveforms (Saw/Square/Triangle/TriangleMod).
                with ({ { kOsc1Wave, 5 }, { kOsc2Range, 7 } });
                break;
            case kModDestination:
                with ({ { kOsc1Wave, 5 }, { kPitchEnvDepth, 32 }, { kPitchEnvDecay, 60 }, { kXmod, 40 }, { kOsc2Range, 7 } });
                break;
            case kPitchLfo:
                break;
            case kPitchEnvDepth:
                rule.reach = Reach::NewNotes;
                rule.reason = "pitch envelope triggers on note-on and has already decayed to zero on held notes";
                break;
            case kPitchEnvAttack:
                with ({ { kPitchEnvDepth, 40 }, { kPitchEnvDecay, 60 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "pitch envelope attack runs only right after note-on";
                break;
            case kPitchEnvDecay:
                with ({ { kPitchEnvDepth, 40 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "pitch envelope decay runs after note-on and has already finished on held notes";
                break;
            case kFilterType:
            case kFilterSlope:
                with ({ { kCutoff, 60 } });
                break;
            case kResonance:
                with ({ { kCutoff, 72 } });
                break;
            case kKeyFollow:
                with ({ { kCutoff, 64 } });
                break;
            case kFilterLfo:
                with ({ { kCutoff, 72 } });
                break;
            case kFilterEnvDepth:
                with ({ { kCutoff, 64 } });
                break;
            case kFilterAttack:
                with ({ { kCutoff, 50 }, { kFilterEnvDepth, 48 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "filter envelope attack runs from note-on; held notes have passed it";
                break;
            case kFilterDecay:
                with ({ { kCutoff, 50 }, { kFilterEnvDepth, 48 }, { kFilterSustain, 24 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "filter envelope decay falls from the peak reached shortly after note-on";
                break;
            case kFilterSustain:
                with ({ { kCutoff, 50 }, { kFilterEnvDepth, 48 } });
                break;
            case kFilterRelease:
                with ({ { kCutoff, 50 }, { kFilterEnvDepth, 48 }, { kAmpRelease, 64 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "filter envelope release starts on note-off, after the held-note window";
                break;
            case kPanMode:
                with ({ { kAmpLfo, 48 } });
                break;
            case kAmpAttack:
                rule.reach = Reach::NewNotes;
                rule.reason = "amp envelope attack ramps up from note-on; held notes are already at sustain";
                break;
            case kAmpDecay:
                with ({ { kAmpSustain, 48 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "amp envelope decay runs between attack and sustain, before held-note steady state";
                break;
            case kAmpRelease:
                rule.reach = Reach::NewNotes;
                rule.reason = "amp envelope release begins only after note-off";
                break;
            case kLfo1Wave:
                with ({ { kPitchLfo, 32 } });
                break;
            case kLfo1Rate:
                with ({ { kPitchLfo, 32 } });
                rule.history = "LFO 1 phase advances at the rate played before the change";
                break;
            case kLfo1Fade:
                with ({ { kPitchLfo, 32 }, { kLfo1Rate, 64 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "LFO 1 fade ramps in from note-on; held notes have already faded in when fade starts at 0";
                break;
            case kLfo1Sync:
                with ({ { kPitchLfo, 32 }, { kLfo1Rate, 96 } });
                rule.history = "LFO 1 phase follows the rate trajectory played before the change";
                break;
            case kLfo1Retrig:
                with ({ { kPitchLfo, 32 }, { kLfo1Rate, 40 }, { kLfo1Wave, 1 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "LFO 1 phase retrig resets phase only on note-on";
                break;
            case kLfo2Rate:
            case kLfo2Pitch:
            case kLfo2Filter:
            case kLfo2Amp:
            case kAftertouchCutoff:
            case kAftertouchLfo2:
                rule.reach = Reach::Exempt;
                rule.reason = "LongPhrase sends notes and pitch bend with rest mod wheel (CC1=0) and zero channel pressure; Modulation/Tier1Features suites cover mod wheel and aftertouch";
                break;
            case kChorusType:
                with ({ { kChorusLevel, 80 } });
                break;
            case kDelayType:
            case kDelayTime:
            case kDelayFeedback:
                with ({ { kDelayLevel, 80 } });
                break;
            case kDelaySync:
                with ({ { kDelayLevel, 80 } });
                if (Denormalised (kDelaySync, value) >= 10)
                    rule.history = "delay buffer carries echoes written before the change at the previous long delay time";
                break;
            case kMono:
                // Poly vs Mono differs on the 3-note held chord (voice stealing) and new chords.
                break;
            case kLegato:
                with ({ { kMono, 1 }, { kAmpAttack, 32 }, { kAmpDecay, 48 }, { kAmpSustain, 64 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "legato suppresses envelope retrigger only on overlapping note-on, not held notes";
                rule.history = "legato behaviour depends on overlapping key state at note-on";
                break;
            case kPortamento:
                with ({ { kMono, 1 }, { kPortamentoTime, 64 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "portamento glides from the previous pitch when a new note triggers";
                rule.history = "glide starts from the voice's previous note pitch";
                break;
            case kPortamentoTime:
                with ({ { kMono, 1 }, { kPortamento, 1 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "portamento glide rate acts when a new note triggers";
                rule.history = "glide starts from the voice's previous note pitch";
                break;
            case kBendRange:
                rule.reach = Reach::NewNotes;
                rule.reason = "bend range scales pitch bend, which rests at zero during the held window and bends during probes";
                break;
            case kVelocity:
                rule.reach = Reach::NewNotes;
                rule.reason = "velocity sensitivity is sampled on note-on";
                break;
            case kFilterVelocity:
                with ({ { kCutoff, 64 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "filter velocity sensitivity is sampled on note-on";
                break;
            case kUnison:
                rule.history = "unison voice phases and allocation order follow the play history";
                break;
            case kUnisonDetune:
                with ({ { kUnison, 1 } });
                break;
            case kUnisonSpread:
                with ({ { kUnison, 1 }, { kUnisonDetune, 24 } });
                break;
            case kArpMode:
                with ({ { kArp, 1 } });
                if (Denormalised (kArpMode, value) == static_cast<int> (ArpMode::AsPlayed))
                {
                    rule.reach = Reach::Exempt;
                    rule.reason = "LongPhrase strikes held chord and probes in ascending pitch order, matching Up mode; UnisonAndArp tests out-of-order chords";
                    rule.history = "LongPhrase warmup notes before t=6s arrive out of ascending order";
                }
                else if (Denormalised (kArpMode, value) == static_cast<int> (ArpMode::Random))
                {
                    rule.history = "random arpeggiator PRNG state advances with each step played before the change";
                }
                break;
            case kArpRange:
            case kArpRate:
            case kArpGate:
                with ({ { kArp, 1 } });
                break;
            case kArpHold:
                with ({ { kArp, 1 } });
                rule.reach = Reach::NewNotes;
                rule.reason = "arp hold latches notes after note-off";
                break;
            default:
                break;
        }
        (void) value;
        return rule;
    }

private:
    Patch ToPatch (const std::vector<float>& vals) const
    {
        Patch p;
        for (int i = 0; i < kControlCount; ++i)
            applyControl (p, i, Denormalised (i, vals[static_cast<std::size_t> (i)]));
        return p;
    }

    static bool Sounds (const Patch& p)
    {
        if (p.level < 12)
            return false;
        if (p.amp.attack > 70)
            return false;
        if (p.amp.sustain < 16 && p.amp.decay < 45)
            return false;
        if (p.filter.type == FilterType::LowPass && p.filter.cutoff < 18 && p.filter.envDepth <= 0)
            return false;
        if (p.filter.type == FilterType::HighPass && p.filter.cutoff > 110)
            return false;
        if (p.filter.type == FilterType::BandPass && (p.filter.cutoff < 15 || p.filter.cutoff > 115))
            return false;
        if (p.osc1.wave == Wave1::FeedbackOsc && p.balance < -50 && p.osc1.ctrl2 < 10)
            return false;
        if (p.arp.on && p.arp.gate < 25)
            return false;
        return true;
    }

    void Apply()
    {
        const Patch p = ToPatch (std::vector<float> (values_.begin(), values_.end()));
        engine_->setPatch (Part::Upper, p);
    }

    std::unique_ptr<Engine> engine_;
    std::array<float, kControlCount> values_ {};
};
} // namespace

int main (int argc, char** argv)
{
    return protocodus::matrix::Main (argc, argv, [] { return std::make_unique<TranceraDevice>(); });
}
