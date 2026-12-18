// U4 input fuzzing of the JUCE-free Trancera engine through the shared
// portfolio harness (Tests/FuzzHarness.h is a byte-identical copy of the
// master; change it in reason-rack-extensions). Every input starts from a
// fresh engine, so a saved crash replays alone; commands and rendered frames
// are bounded whatever the input length.
#include "TranceraControls.h"
#include "TranceraEngine.h"
#include "FuzzHarness.h"

#include <algorithm>
#include <cmath>
#include <memory>

extern "C" int LLVMFuzzerTestOneInput (const std::uint8_t* data, std::size_t size)
{
    using namespace protocodus::fuzz;
    using namespace trancera;
    Input input { data, size };

    auto engine = std::make_unique<Engine>();
    const bool dualCapable = (input.Byte() & 1) != 0;
    engine->prepare (input.Rate(), input.Word(), dualCapable);

    Patch upper;
    Patch lower;
    Performance perf;
    constexpr std::size_t maxFrames = 512;
    Sentinels<maxFrames> block;
    Sentinels<maxFrames> partA;
    Sentinels<maxFrames> partB;

    const auto applyRawControl = [&] (Patch& p, int ctrl, float raw)
    {
        const ControlInfo& info = kControls[static_cast<std::size_t> (ctrl)];
        const double span = static_cast<double> (info.max - info.min);
        const int value = std::isfinite (raw)
            ? static_cast<int> (std::clamp (static_cast<double> (info.min) + static_cast<double> (raw) * span,
                                            -1.0e6, 1.0e6))
            : info.initial;
        applyControl (p, ctrl, value);
    };

    for (int command = 0; command < 64 && ! input.Empty(); ++command)
    {
        switch (input.Pick (9))
        {
            case 0:
            case 1:
            {
                const int key = static_cast<int> (input.Byte()) - 32;
                const int vel = static_cast<int> (input.Byte()) - 16;
                if ((input.Byte() & 1) != 0)
                    engine->noteOn (key, vel);
                else
                    engine->noteOff (key);
                break;
            }
            case 2:
            {
                const int ctrl = static_cast<int> (input.Pick (kControlCount));
                Patch& target = (input.Byte() & 1) != 0 ? lower : upper;
                applyRawControl (target, ctrl, input.Scalar());
                engine->setPatch ((&target == &upper) ? Part::Upper : Part::Lower, target);
                break;
            }
            case 3:
            {
                const int pctrl = static_cast<int> (input.Pick (kPerfControlCount));
                const ControlInfo& info = kPerformanceControls[static_cast<std::size_t> (pctrl)];
                const float raw = input.Scalar();
                const int val = std::isfinite (raw)
                    ? static_cast<int> (std::clamp (static_cast<double> (info.min)
                                                    + static_cast<double> (raw) * (info.max - info.min),
                                                    -1.0e4, 1.0e4))
                    : info.initial;
                applyPerformanceControl (perf, pctrl, val);
                engine->setMode (perf.keyMode);
                engine->setSplitPoint (perf.splitPoint);
                engine->setPartDetune (perf.partDetune);
                engine->setVoiceAssign (perf.voiceAssign);
                engine->setArpDestination (perf.arpDestination);
                engine->setActivePart (perf.activePart);
                break;
            }
            case 4:
                switch (input.Pick (4))
                {
                    case 0: engine->pitchBend (static_cast<double> (input.Scalar()) * 2.0 - 1.0); break;
                    case 1: engine->modWheel (static_cast<double> (input.Scalar())); break;
                    case 2: engine->aftertouch (static_cast<double> (input.Scalar())); break;
                    default: engine->sustain ((input.Byte() & 1) != 0); break;
                }
                break;
            case 5:
                switch (input.Pick (4))
                {
                    case 0: engine->setTune (static_cast<double> (input.Scalar()) * 200.0 - 100.0); break;
                    case 1: engine->setTempo (static_cast<double> (input.Scalar()) * 320.0); break;
                    case 2: engine->setVolume (static_cast<double> (input.Scalar()) * 2.0); break;
                    default: engine->setTransport ((input.Byte() & 1) != 0, static_cast<double> (input.Scalar()) * 1000.0); break;
                }
                break;
            case 6:
            {
                ContinuousMod mod;
                mod.cutoff = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.resonance = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.osc1Ctrl1 = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.osc1Ctrl2 = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.xmod = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.balance = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.lfo1Rate = static_cast<double> (input.Scalar()) * 2.0 - 1.0;
                mod.level = static_cast<double> (input.Scalar());
                mod.levelActive = (input.Byte() & 1) != 0;
                engine->setContinuousMod (mod);
                break;
            }
            case 7:
                switch (input.Pick (4))
                {
                    case 0: engine->setDacEnabled ((input.Byte() & 1) != 0); break;
                    case 1: engine->setMonoOutput ((input.Byte() & 1) != 0); break;
                    case 2: engine->setOutputNode (static_cast<OutputNode> (input.Pick (3))); break;
                    default: engine->allNotesOff(); break;
                }
                break;
            default:
                if ((input.Byte() & 1) != 0)
                    engine->reset();
                else
                    engine->prepare (input.Rate(), input.Word(), dualCapable);
                break;
        }

        const auto frames = 1 + input.Word() % maxFrames;
        block.Arm();
        if (dualCapable && (input.Byte() & 1) != 0)
        {
            partA.Arm();
            partB.Arm();
            engine->render (block.Left(), block.Right(), static_cast<int> (frames),
                            partA.Left(), partA.Right(), partB.Left(), partB.Right());
            partA.Check (frames);
            partB.Check (frames);
        }
        else
        {
            engine->render (block.Left(), block.Right(), static_cast<int> (frames));
        }
        block.Check (frames);

        constexpr float ceiling = 4.0f;
        for (std::size_t i = 0; i < frames; ++i)
            Require (std::fabs (block.Left()[i]) <= ceiling && std::fabs (block.Right()[i]) <= ceiling);
        Require (engine->activeVoices() >= 0 && engine->activeVoices() <= Engine::maxVoices);
    }
    return 0;
}
