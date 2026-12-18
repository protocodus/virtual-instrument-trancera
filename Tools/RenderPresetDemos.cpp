// Renders Trancera's curated README demos from Docs/audio/midi through
// trancera::Engine with the shared portfolio renderer (Tools/PresetDemoRenderer.h).
//
//   RenderTranceraPresetDemos [--jobs N] Docs/audio/midi <out-dir>
//   RenderTranceraPresetDemos [--jobs N] --check Docs/audio/midi
//   RenderTranceraPresetDemos --cpu [--repeats N] [--json FILE] [--note TEXT] Docs/audio/midi

#include "TranceraControls.h"
#include "TranceraEngine.h"
#include "PresetDemoRenderer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
namespace demos = protocodus::demos;
using namespace trancera;

double PhraseTempo (const std::filesystem::path& path)
{
    std::ifstream file (path, std::ios::binary);
    const std::vector<unsigned char> data ((std::istreambuf_iterator<char> (file)), {});
    for (std::size_t i = 0; i + 6 <= data.size(); ++i)
    {
        if (data[i] == 0xFF && data[i + 1] == 0x51 && data[i + 2] == 0x03)
        {
            const auto us = (static_cast<unsigned> (data[i + 3]) << 16)
                          | (static_cast<unsigned> (data[i + 4]) << 8)
                          | static_cast<unsigned> (data[i + 5]);
            if (us > 0)
                return 60.0e6 / static_cast<double> (us);
        }
    }
    return 120.0;
}

struct DemoSpec
{
    std::size_t number; // 1-based preset number matching Docs/audio/midi/<NNN>-*.mid
    const char* name;
    std::vector<std::pair<int, int>> upper;
    std::vector<std::pair<int, int>> lower;
    std::vector<std::pair<int, int>> perf;
    bool dac { true };
};

const std::vector<DemoSpec>& CuratedSpecs()
{
    static const std::vector<DemoSpec> specs {
        {
            20, "Unison Trance Sub",
            {
                { kOsc1Wave, 4 }, { kOsc1Ctrl1, 26 }, { kOsc2Wave, 2 }, { kOsc2Range, -12 },
                { kBalance, -24 }, { kOscShift, -1 }, { kFilterSlope, 1 }, { kCutoff, 42 },
                { kResonance, 18 }, { kKeyFollow, 16 }, { kFilterEnvDepth, 34 },
                { kFilterDecay, 40 }, { kFilterSustain, 16 }, { kFilterRelease, 16 },
                { kLevel, 102 }, { kAmpDecay, 62 }, { kAmpSustain, 108 }, { kAmpRelease, 16 },
                { kMono, 1 }, { kLegato, 1 }, { kBass, 12 }, { kVelocity, 40 },
                { kAftertouchCutoff, 24 }
            },
            {
                { kOsc1Wave, 0 }, { kOsc1Ctrl1, 54 }, { kOsc1Ctrl2, 90 }, { kOsc2Wave, 1 },
                { kOsc2Fine, -5 }, { kBalance, -32 }, { kFilterSlope, 1 }, { kCutoff, 56 },
                { kResonance, 28 }, { kKeyFollow, 22 }, { kFilterEnvDepth, 46 },
                { kFilterVelocity, 28 }, { kFilterDecay, 42 }, { kFilterSustain, 18 },
                { kFilterRelease, 16 }, { kLevel, 88 }, { kAmpDecay, 58 }, { kAmpSustain, 96 },
                { kAmpRelease, 16 }, { kMono, 1 }, { kLegato, 1 }, { kUnison, 1 },
                { kUnisonDetune, 14 }, { kUnisonSpread, 72 }, { kChorusType, 3 },
                { kChorusLevel, 16 }, { kTreble, 8 }, { kVelocity, 48 }
            },
            { { kKeyMode, 1 }, { kVoiceAssign, 2 }, { kPartDetune, 8 }, { kArpDestination, 0 } },
            true
        },
        {
            40, "Wide Unison Strings",
            {
                { kOsc1Wave, 0 }, { kOsc1Ctrl1, 68 }, { kOsc1Ctrl2, 98 }, { kOsc2Wave, 1 },
                { kOsc2Fine, 6 }, { kBalance, -26 }, { kFilterSlope, 0 }, { kCutoff, 76 },
                { kResonance, 10 }, { kKeyFollow, 26 }, { kFilterEnvDepth, 22 },
                { kFilterVelocity, 24 }, { kFilterAttack, 38 }, { kFilterDecay, 74 },
                { kFilterSustain, 94 }, { kFilterRelease, 54 }, { kLevel, 78 },
                { kAmpAttack, 40 }, { kAmpDecay, 86 }, { kAmpSustain, 116 }, { kAmpRelease, 54 },
                { kUnison, 1 }, { kUnisonDetune, 18 }, { kUnisonSpread, 88 },
                { kLfo2Rate, 64 }, { kLfo2Pitch, 6 }, { kChorusType, 1 }, { kChorusLevel, 22 },
                { kVelocity, 34 }, { kAftertouchCutoff, 24 }, { kAftertouchLfo2, 64 }
            },
            {
                { kOsc1Wave, 4 }, { kOsc1Ctrl1, 48 }, { kOsc1Ctrl2, 40 }, { kOsc2Wave, 2 },
                { kOsc2Fine, -5 }, { kBalance, -20 }, { kPartTranspose, 12 }, { kLfo1Wave, 0 },
                { kLfo1Rate, 28 }, { kFilterType, 0 }, { kFilterSlope, 0 }, { kCutoff, 42 },
                { kResonance, 10 }, { kKeyFollow, 26 }, { kFilterEnvDepth, 16 },
                { kFilterAttack, 52 }, { kFilterDecay, 76 }, { kFilterSustain, 88 },
                { kFilterRelease, 58 }, { kLevel, 78 }, { kAmpAttack, 52 }, { kAmpDecay, 86 },
                { kAmpSustain, 110 }, { kAmpRelease, 58 }, { kDelayType, 0 }, { kDelaySync, 9 },
                { kDelayFeedback, 22 }, { kDelayLevel, 16 }, { kTreble, 8 }
            },
            { { kKeyMode, 1 }, { kVoiceAssign, 2 }, { kPartDetune, 8 }, { kArpDestination, 0 } },
            true
        },
        {
            58, "Tine FM Electric",
            {
                { kOsc1Wave, 6 }, { kOsc1Ctrl1, 18 }, { kOsc2Wave, 2 }, { kOsc2Range, 12 },
                { kOsc2Fine, 4 }, { kXmod, 38 }, { kBalance, -44 }, { kPanMode, 1 },
                { kAmpLfo, 22 }, { kLfo1Wave, 0 }, { kLfo1Rate, 34 }, { kFilterSlope, 0 },
                { kCutoff, 78 }, { kResonance, 10 }, { kKeyFollow, 28 }, { kFilterEnvDepth, 28 },
                { kFilterDecay, 42 }, { kFilterSustain, 32 }, { kFilterRelease, 28 },
                { kLevel, 118 }, { kAmpDecay, 68 }, { kAmpSustain, 52 }, { kAmpRelease, 28 },
                { kTreble, 6 }, { kVelocity, 64 }
            },
            {},
            {},
            true
        },
        {
            75, "Super Saw Lead",
            {
                { kOsc1Wave, 0 }, { kOsc1Ctrl1, 62 }, { kOsc1Ctrl2, 96 }, { kOsc2Wave, 1 },
                { kOsc2Fine, -4 }, { kBalance, -36 }, { kFilterSlope, 1 }, { kCutoff, 94 },
                { kResonance, 10 }, { kKeyFollow, 24 }, { kFilterEnvDepth, 20 },
                { kFilterDecay, 48 }, { kFilterSustain, 76 }, { kFilterRelease, 32 },
                { kLevel, 126 }, { kAmpDecay, 60 }, { kAmpSustain, 112 }, { kAmpRelease, 28 },
                { kLfo2Pitch, 10 }, { kChorusType, 3 }, { kChorusLevel, 24 },
                { kDelayType, 0 }, { kDelayTime, 74 }, { kDelayFeedback, 24 }, { kDelayLevel, 16 },
                { kTreble, 6 }, { kVelocity, 36 }, { kAftertouchCutoff, 24 }, { kAftertouchLfo2, 64 }
            },
            {},
            {},
            true
        },
        {
            85, "Evolving Unison Horizon",
            {
                { kOsc1Wave, 0 }, { kOsc1Ctrl1, 76 }, { kOsc1Ctrl2, 102 }, { kOsc2Wave, 2 },
                { kOsc2Fine, 6 }, { kBalance, -28 }, { kLfo1Wave, 0 }, { kLfo1Rate, 34 },
                { kLfo1Sync, 1 }, { kFilterLfo, 18 }, { kFilterSlope, 0 }, { kCutoff, 64 },
                { kResonance, 18 }, { kKeyFollow, 26 }, { kFilterEnvDepth, 24 },
                { kFilterVelocity, 24 }, { kFilterAttack, 44 }, { kFilterDecay, 74 },
                { kFilterSustain, 72 }, { kFilterRelease, 56 }, { kLevel, 79 },
                { kAmpAttack, 46 }, { kAmpDecay, 86 }, { kAmpSustain, 116 }, { kAmpRelease, 58 },
                { kUnison, 1 }, { kUnisonDetune, 20 }, { kUnisonSpread, 92 },
                { kChorusType, 1 }, { kChorusLevel, 24 },
                { kAftertouchCutoff, 28 }, { kAftertouchLfo2, 64 }
            },
            {
                { kOsc1Wave, 6 }, { kOsc1Ctrl1, 38 }, { kOsc2Wave, 0 }, { kOsc2Width, 40 },
                { kOsc2Pwm, 44 }, { kBalance, -18 }, { kPartTranspose, 12 }, { kLfo1Wave, 0 },
                { kLfo1Rate, 22 }, { kFilterLfo, 14 }, { kFilterType, 0 }, { kFilterSlope, 0 },
                { kCutoff, 44 }, { kResonance, 16 }, { kKeyFollow, 26 }, { kFilterEnvDepth, 18 },
                { kFilterAttack, 56 }, { kFilterDecay, 78 }, { kFilterSustain, 76 },
                { kFilterRelease, 60 }, { kLevel, 79 }, { kAmpAttack, 56 }, { kAmpDecay, 88 },
                { kAmpSustain, 110 }, { kAmpRelease, 60 }, { kDelayType, 0 }, { kDelaySync, 9 },
                { kDelayFeedback, 28 }, { kDelayLevel, 20 }, { kTreble, 8 }
            },
            { { kKeyMode, 1 }, { kVoiceAssign, 2 }, { kPartDetune, 10 }, { kArpDestination, 0 } },
            true
        },
        {
            105, "Euphoric 16th Trance Arp",
            {
                { kOsc1Wave, 0 }, { kOsc1Ctrl1, 64 }, { kOsc1Ctrl2, 98 }, { kOsc2Wave, 1 },
                { kOsc2Fine, -4 }, { kBalance, -30 }, { kFilterSlope, 1 }, { kCutoff, 56 },
                { kResonance, 18 }, { kKeyFollow, 24 }, { kFilterEnvDepth, 48 },
                { kFilterVelocity, 28 }, { kFilterDecay, 44 }, { kFilterSustain, 24 },
                { kFilterRelease, 24 }, { kLevel, 105 }, { kAmpDecay, 58 }, { kAmpSustain, 42 },
                { kAmpRelease, 24 }, { kUnison, 1 }, { kUnisonDetune, 14 }, { kUnisonSpread, 72 },
                { kChorusType, 3 }, { kChorusLevel, 20 }, { kDelayType, 0 }, { kDelaySync, 8 },
                { kDelayFeedback, 28 }, { kDelayLevel, 20 }, { kTreble, 8 }, { kVelocity, 40 },
                { kArp, 1 }, { kArpMode, 0 }, { kArpRange, 2 }, { kArpRate, 5 }, { kArpGate, 76 },
                { kAftertouchCutoff, 28 }
            },
            {
                { kOsc1Wave, 4 }, { kOsc1Ctrl1, 30 }, { kOsc2Wave, 2 }, { kOsc2Fine, 5 },
                { kBalance, -22 }, { kPartTranspose, 12 }, { kFilterSlope, 0 }, { kCutoff, 68 },
                { kResonance, 14 }, { kKeyFollow, 26 }, { kFilterEnvDepth, 38 },
                { kFilterDecay, 32 }, { kFilterSustain, 14 }, { kFilterRelease, 22 },
                { kLevel, 89 }, { kAmpDecay, 44 }, { kAmpSustain, 22 }, { kAmpRelease, 22 },
                { kDelayType, 1 }, { kDelaySync, 6 }, { kDelayFeedback, 24 }, { kDelayLevel, 18 },
                { kVelocity, 40 }
            },
            { { kKeyMode, 1 }, { kVoiceAssign, 2 }, { kPartDetune, 8 }, { kArpDestination, 0 } },
            true
        },
        {
            129, "Hard Sync Tear",
            {
                { kOsc1Wave, 5 }, { kOsc1Ctrl1, 28 }, { kOsc2Wave, 1 }, { kOsc2Sync, 1 },
                { kOsc2Range, 12 }, { kBalance, 48 }, { kModDestination, 1 },
                { kPitchEnvDepth, 34 }, { kPitchEnvDecay, 48 }, { kFilterSlope, 0 },
                { kCutoff, 96 }, { kResonance, 16 }, { kKeyFollow, 18 }, { kLevel, 118 },
                { kAmpRelease, 24 }, { kMono, 1 }, { kLegato, 1 }, { kPortamento, 1 },
                { kPortamentoTime, 14 }, { kDelayType, 3 }, { kDelayTime, 62 },
                { kDelayFeedback, 22 }, { kDelayLevel, 16 }
            },
            {},
            {},
            true
        },
        {
            147, "Desert Storm Saw",
            {
                { kOsc1Wave, 0 }, { kOsc1Ctrl1, 76 }, { kOsc1Ctrl2, 106 }, { kOsc2Wave, 1 },
                { kOsc2Range, -12 }, { kOsc2Fine, 6 }, { kBalance, -30 }, { kFilterSlope, 0 },
                { kCutoff, 72 }, { kResonance, 24 }, { kKeyFollow, 26 }, { kFilterEnvDepth, 46 },
                { kFilterVelocity, 30 }, { kFilterDecay, 36 }, { kFilterSustain, 52 },
                { kFilterRelease, 20 }, { kUnison, 1 }, { kUnisonDetune, 14 }, { kUnisonSpread, 58 },
                { kLevel, 95 }, { kAmpDecay, 58 }, { kAmpSustain, 100 }, { kAmpRelease, 18 },
                { kChorusType, 3 }, { kChorusLevel, 26 }, { kDelayType, 0 }, { kDelaySync, 5 },
                { kDelayFeedback, 28 }, { kDelayLevel, 22 }, { kBass, 8 }, { kTreble, 12 },
                { kVelocity, 42 }, { kAftertouchCutoff, 26 }
            },
            {
                { kOsc1Wave, 5 }, { kOsc1Ctrl1, 28 }, { kOsc2Wave, 0 }, { kOsc2Range, 12 },
                { kOsc2Width, 24 }, { kBalance, -18 }, { kFilterSlope, 1 }, { kCutoff, 74 },
                { kResonance, 20 }, { kKeyFollow, 24 }, { kFilterEnvDepth, 42 },
                { kFilterDecay, 34 }, { kFilterSustain, 46 }, { kFilterRelease, 20 },
                { kLevel, 82 }, { kAmpDecay, 54 }, { kAmpSustain, 92 }, { kAmpRelease, 18 },
                { kDelayType, 1 }, { kDelaySync, 5 }, { kDelayFeedback, 24 }, { kDelayLevel, 18 },
                { kTreble, 10 }, { kVelocity, 42 }
            },
            { { kKeyMode, 1 }, { kVoiceAssign, 2 }, { kPartDetune, 10 }, { kArpDestination, 0 } },
            true
        }
    };
    return specs;
}

class TranceraVoice final : public demos::Voice
{
public:
    TranceraVoice (const DemoSpec& spec, double sampleRate, std::uint32_t seed, double bpm)
        : engine_ (std::make_unique<Engine>())
    {
        engine_->prepare (sampleRate, seed);
        engine_->setTempo (bpm);
        engine_->setDacEnabled (spec.dac);

        Performance perf;
        for (const auto& [ctrl, val] : spec.upper)
            applyControl (perf.upper, ctrl, val);
        for (const auto& [ctrl, val] : spec.lower)
            applyControl (perf.lower, ctrl, val);
        for (const auto& [ctrl, val] : spec.perf)
            applyPerformanceControl (perf, ctrl, val);

        engine_->setMode (perf.keyMode);
        engine_->setSplitPoint (perf.splitPoint);
        engine_->setPartDetune (perf.partDetune);
        engine_->setVoiceAssign (perf.voiceAssign);
        engine_->setArpDestination (perf.arpDestination);
        engine_->setActivePart (perf.activePart);
        engine_->setPatch (Part::Upper, perf.upper);
        engine_->setPatch (Part::Lower, perf.lower);
    }

    void Midi (const std::uint8_t* bytes, int size) override
    {
        if (size < 2)
            return;
        const int kind = bytes[0] & 0xF0;
        switch (kind)
        {
            case 0x90:
                if (size >= 3)
                {
                    if (bytes[2] == 0)
                        engine_->noteOff (bytes[1]);
                    else
                        engine_->noteOn (bytes[1], bytes[2]);
                }
                break;
            case 0x80:
                engine_->noteOff (bytes[1]);
                break;
            case 0xB0:
                if (size >= 3)
                {
                    if (bytes[1] == 1)
                        engine_->modWheel (bytes[2] / 127.0);
                    else if (bytes[1] == 64)
                        engine_->sustain (bytes[2] >= 64);
                    else if (bytes[1] == 123 || bytes[1] == 120)
                        engine_->allNotesOff();
                }
                break;
            case 0xD0:
                engine_->aftertouch (bytes[1] / 127.0);
                break;
            case 0xE0:
                if (size >= 3)
                {
                    const int raw = (static_cast<int> (bytes[2]) << 7) | static_cast<int> (bytes[1]);
                    engine_->pitchBend ((raw - 8192) / 8192.0);
                }
                break;
            default:
                throw std::runtime_error ("unsupported MIDI message " + std::to_string (bytes[0]));
        }
    }

    void Render (float* left, float* right, int frames) override { engine_->render (left, right, frames); }

private:
    std::unique_ptr<Engine> engine_;
};
} // namespace

int main (int argc, char** argv)
{
    demos::Instrument instrument;
    instrument.name = "Trancera";
    instrument.ceiling = 1.5f;
    // Left at 0 until a CI runner measurement pins the U7 budget.
    instrument.cpuBudget = 0.0;

    constexpr std::size_t kBankSize = 160;
    instrument.presets.resize (kBankSize);
    for (std::size_t i = 0; i < kBankSize; ++i)
        instrument.presets[i] = "Preset " + std::to_string (i + 1);
    for (const auto& spec : CuratedSpecs())
        instrument.presets.at (spec.number - 1) = spec.name;

    std::filesystem::path midiDir;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--jobs" || arg == "--repeats" || arg == "--json" || arg == "--note")
            ++i;
        else if (arg.rfind ("--", 0) != 0)
        {
            midiDir = arg;
            break;
        }
    }

    std::vector<double> tempos (kBankSize, 120.0);
    if (! midiDir.empty())
    {
        for (const auto& spec : CuratedSpecs())
        {
            const std::size_t idx = spec.number - 1;
            const auto path = midiDir / (demos::detail::Stem (instrument, idx) + ".mid");
            if (std::filesystem::is_regular_file (path))
                tempos[idx] = PhraseTempo (path);
        }
    }

    instrument.open = [tempos] (std::size_t preset, double sampleRate, int, std::uint32_t seed) -> std::unique_ptr<demos::Voice>
    {
        for (const auto& spec : CuratedSpecs())
            if (spec.number - 1 == preset)
                return std::make_unique<TranceraVoice> (spec, sampleRate, seed, tempos[preset]);
        throw std::runtime_error ("no demo patch spec for preset " + std::to_string (preset + 1));
    };

    return demos::Main (argc, argv, instrument);
}
