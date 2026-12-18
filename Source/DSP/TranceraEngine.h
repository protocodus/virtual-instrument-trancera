// The instrument: two parts sharing eight voices, at 88.2 kHz inside.
#pragma once

#include "AnalogOutput.h"
#include "Arpeggiator.h"
#include "Effects.h"
#include "Envelope.h"
#include "Filter.h"
#include "Oscillators.h"
#include "Resampler.h"

#include <array>

namespace trancera
{
struct ContinuousMod
{
    double cutoff { 0.0 };    // normalized additive offset [-1..1] -> [-127..127]
    double resonance { 0.0 }; // normalized additive offset [-1..1] -> [-127..127]
    double osc1Ctrl1 { 0.0 }; // normalized additive offset [-1..1]
    double osc1Ctrl2 { 0.0 }; // normalized additive offset [-1..1]
    double xmod { 0.0 };      // normalized additive offset [-1..1]
    double balance { 0.0 };   // normalized additive offset [-1..1] -> [-127..127]
    double lfo1Rate { 0.0 };  // normalized additive offset [-1..1] -> [-127..127]
    double level { 1.0 };     // multiplicative scale [0..1] when levelActive is true
    bool levelActive { false };
};

class Engine
{
public:
    static constexpr int maxVoices = 8; // OM p.129

    // Allocates. Everything below is safe on the audio thread.
    void prepare (double hostRate, std::uint32_t seed = 8000, bool dualCapable = true);
    void reset() noexcept;

    void setPatch (Part part, const Patch& patch) noexcept;
    void setMode (KeyMode mode) noexcept;
    void setActivePart (Part part) noexcept;
    [[nodiscard]] Part activePart() const noexcept { return singlePart_; }
    void setSplitPoint (int note) noexcept;
    void setPartDetune (int cents) noexcept;
    void setVoiceAssign (VoiceAssign assign) noexcept;
    void setArpDestination (ArpDestination dest) noexcept;
    void setOutputNode (OutputNode node) noexcept
    {
        output_.prepare (node);
        partOutput_[0].prepare (node);
        partOutput_[1].prepare (node);
    }
    // Enables or bypasses the DAC and analogue output stage (on by default).
    void setDacEnabled (bool on) noexcept
    {
        if (everTriggered_ && on != output_.dacEnabled())
            silentTicks_ = 0;
        output_.setDacEnabled (on);
        partOutput_[0].setDacEnabled (on);
        partOutput_[1].setDacEnabled (on);
    }
    [[nodiscard]] bool dacEnabled() const noexcept { return output_.dacEnabled(); }
    void setAnalogColor (bool on) noexcept { setDacEnabled (on); }
    void setMonoOutput (bool mono) noexcept;
    void setVolume (double gain) noexcept { volume_ = protocodus::dsp::math::IsFinite (gain) ? std::clamp (gain, 0.0, 2.0) : 1.0; }
    // A host's master tuning, in cents, on every note (held ones too).
    void setTune (double cents) noexcept;
    void setTransport (bool playing, double beatPos) noexcept;
    void setContinuousMod (const ContinuousMod& mod) noexcept;

    void noteOn (int note, int velocity) noexcept;
    void noteOff (int note) noexcept;
    void allNotesOff() noexcept;
    void pitchBend (double value) noexcept;
    void modWheel (double value) noexcept;
    void aftertouch (double value) noexcept;
    void sustain (bool down) noexcept;
    void setTempo (double bpm) noexcept;

    void render (float* left, float* right, int frames) noexcept;
    void render (float* left, float* right, int frames,
                 float* partALeft, float* partARight,
                 float* partBLeft, float* partBRight) noexcept;
    [[nodiscard]] int activeVoices() const noexcept;
    [[nodiscard]] double lfo1Output() const noexcept;
    [[nodiscard]] double lfo2Output() const noexcept;
    [[nodiscard]] double filterEnvOutput() const noexcept;
    [[nodiscard]] double ampEnvOutput() const noexcept;

private:
    enum class ModeFadeState : std::uint8_t { Idle, FadeOut, FadeIn };

    struct Voice
    {
        OscillatorPair oscillators;
        Filter filter;
        Envelope ampEnv, filterEnv, pitchEnv;
        bool active { false }, held { false }, sustained { false };
        int note { 60 };
        std::uint64_t order { 0 };
        double velocity { 1.0 }, pitch { 60.0 }, target { 60.0 }, detune { 0.0 }, unisonPan { 0.0 };
        double portaDelta { 0.0 };
        int portaRemain { 0 };
        int fadePhase { 16384 };
        int qSnapTicks { 0 };
        Q23 ampBaseQ22 { 0 }, ampTargetQ23 { 0 }, ampSmoothedQ23 { 0 };
        Coeff15 ampAlpha {}, ampSplit {};
        bool ampMoving { false };
        Patch patch; // the part's patch at this voice's velocity (withVelocity)
    };

    struct HeldNote { int note { 0 }, velocity { 0 }; };

    struct PartState
    {
        static constexpr Q23 kPanCenterQ23 = 22784 << 8;
        static constexpr Q23 kGainUnitQ20 = 1 << 20;

        Patch patch;
        ToneControl tone, toneR;
        Delay delay;
        Chorus chorus;
        Random lfoRandom { 0 };
        std::array<HeldNote, 128> keys {};
        int keyCount { 0 };
        std::uint32_t lfo1Phase32 { 0 }, lfo1Step32 { 0 };
        std::uint16_t lfo2Phase { 0 }, lfo2Step { 0 };
        int effAmpLfo { 0 };
        double lfoHeld { 0.0 }, lfo1 { 0.0 }, lfo2 { 0.0 };
        double lastPitch { 60.0 };
        Q23 panLQ23 { kPanCenterQ23 }, panRQ23 { kPanCenterQ23 };
        Q23 panTargetLQ23 { kPanCenterQ23 }, panTargetRQ23 { kPanCenterQ23 };
        Coeff15 panLSplit { splitCoeff15 (kPanCenterQ23) }, panRSplit { splitCoeff15 (kPanCenterQ23) };
        Q23 spreadQ23 { 0 }, spreadTargetQ23 { 0 };
        Q23 patchGainQ20 { kGainUnitQ20 };
        bool hasPlayed { false }, lfoEdge { false }, stereoActive { false };
    };

    struct Span { int first, count; };

    static constexpr int kChunkSize = 64;
    static constexpr int kIdleTicksThreshold = 131072 + 8192 + 4096;

    [[nodiscard]] Span span (int part) const noexcept;
    [[nodiscard]] int partOfVoice (const Voice* v) const noexcept;
    [[nodiscard]] const Voice* latestActiveVoice (int part) const noexcept;
    [[nodiscard]] int firstPart() const noexcept { return mode_ == KeyMode::Single ? static_cast<int> (singlePart_) : 0; }
    [[nodiscard]] int endPart() const noexcept { return mode_ == KeyMode::Single ? static_cast<int> (singlePart_) + 1 : 2; }
    [[nodiscard]] int arpMaskForNote (int note) const noexcept;
    void retargetPlayingArp (int oldMask) noexcept;
    void applyUnisonVoiceParams (int part) noexcept;
    void startPart (int part, int note, int velocity) noexcept;
    void startMono (int part, int note, int velocity, bool retrigger) noexcept;
    void voiceNoteOn (int note, int velocity, int partMask = 3) noexcept;
    void voiceNoteOff (int note, bool obeySustain, int partMask = 3) noexcept;
    void trigger (Voice& voice, int part, int note, int velocity, bool retrigger, bool mayGlide) noexcept;
    void release (Voice& voice, int part) noexcept;
    static void evaluateLfo1 (PartState& state, bool wrapped, bool halfToggle, std::uint32_t phase32) noexcept;
    void updatePartPan (PartState& s) noexcept;
    void control() noexcept;
    void controlVoice (Voice& voice, int part, bool advanceTick, bool cvFast = false) noexcept;
    void refreshVoices (bool cvFast = false) noexcept;
    void stepContinuousMod (int ticks) noexcept;
    void renderChunk (Stereo* out, int n, Stereo* partAOut = nullptr, Stereo* partBOut = nullptr) noexcept;
    void renderTicks (Stereo* out, int count, Stereo* partAOut = nullptr, Stereo* partBOut = nullptr) noexcept;
    void advanceIdleTicks (int ticks) noexcept;
    Stereo tick() noexcept;

    std::array<Voice, maxVoices> voices_ {};
    std::array<PartState, 2> parts_ {};
    AnalogOutput output_;
    std::array<AnalogOutput, 2> partOutput_;
    Resampler resampler_;
    std::array<Resampler, 2> partResampler_;
    Arpeggiator arp_;
    Random random_;
    KeyMode mode_ { KeyMode::Single }, pendingMode_ { KeyMode::Single };
    Part singlePart_ { Part::Upper }, pendingSinglePart_ { Part::Upper };
    VoiceAssign voiceAssign_ { VoiceAssign::Split4_4 }, pendingVoiceAssign_ { VoiceAssign::Split4_4 };
    ArpDestination arpDest_ { ArpDestination::Both };
    int arpPlayingVel_ { 100 };
    ModeFadeState modeFadeState_ { ModeFadeState::Idle };
    int modeFade_ { 128 };
    std::uint32_t seed_ { 8000 };
    std::uint64_t order_ { 0 };
    double hostRate_ { 44100.0 };
    double bend_ { 0.0 }, mod_ { 0.0 }, aftertouch_ { 0.0 }, volume_ { 1.0 }, volCur_ { 1.0 }, volAlpha_ { 0.01 }, tune_ { 0.0 }, tempo_ { 120.0 };
    ContinuousMod contModTarget_ {}, contModCur_ {};
    bool contModActive_ { false }, contModMoving_ { false };
    bool transportPlaying_ { false }, wasIdle_ { false }, monoOutput_ { false }, dualCapable_ { false };
    std::array<bool, 2> partOutConnected_ { { false, false } };
    int partDetune_ { 0 }, splitPoint_ { 60 }, untilControl_ { kEnvelopeInterval }, silentTicks_ { 0 };
    bool sustain_ { false }, everTriggered_ { false };
};
} // namespace trancera
