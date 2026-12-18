#include "TranceraEngine.h"

#include "ProtocodusDSP/Control/Smoother.h"

namespace trancera
{
namespace
{
bool unisonEnabled (const Patch& p) noexcept
{
    return p.unison && p.osc1.wave != Wave1::FeedbackOsc;
}

bool monoUnison (const Patch& p) noexcept
{
    return p.mono && unisonEnabled (p);
}

bool polyUnison (const Patch& p) noexcept
{
    return ! p.mono && unisonEnabled (p);
}

// [measured] LEGATO alone does not make the part monophonic: JE-8086 plays a
// three-note chord on Velo Syncoid (MONO off, LEGATO on) as three voices
// (Tools/blackbox/variants.py, 2026-11-23). It shapes MONO's retriggers only.
// Poly Unison (MONO off, UNISON on) allocates paired voices per key.
bool monophonic (const Patch& p) noexcept
{
    return p.mono || p.osc1.wave == Wave1::FeedbackOsc;
}

double unisonStackPan (int i, int count) noexcept
{
    if (count <= 1)
        return 0.0;
    const int half = count / 2;
    const int k = i < half ? i : (count - 1 - i);
    const double mag = 1.0 - 2.0 * static_cast<double> (k) / static_cast<double> (count - 1);
    const double sign = ((i < half) == ((k & 1) == 0)) ? -1.0 : 1.0;
    return sign * mag;
}

double unisonStackDetune (int i, int count) noexcept
{
    if (count <= 1)
        return 0.0;
    if (count == 8)
    {
        static constexpr double kMono8[8] { -1.0, -0.62, -0.34, -0.11, 0.12, 0.36, 0.64, 1.0 };
        return kMono8[static_cast<std::size_t> (i)];
    }
    if (count == 4)
    {
        static constexpr double kMono4[4] { -1.0, -0.34, 0.36, 1.0 };
        return kMono4[static_cast<std::size_t> (i)];
    }
    return 2.0 * static_cast<double> (i) / static_cast<double> (count - 1) - 1.0;
}

double effectiveModWheel (const Patch& p, double modWheel, double aftertouch) noexcept
{
    return std::min (1.0, modWheel + aftertouch * unit (p.aftertouchLfo2));
}

Stereo unisonStereoHalfGains (double spreadNorm, double voicePan) noexcept
{
    const double x = spreadNorm * voicePan;
    return { 0.5 * protocodus::dsp::math::Sqrt (std::max (0.0, 1.0 - x)),
             0.5 * protocodus::dsp::math::Sqrt (std::max (0.0, 1.0 + x)) };
}

template <class Emit>
void mixVoiceAmp (Q23& ampSmoothedQ23, Q23 ampTargetQ23, const Coeff15& ampAlpha, Coeff15& ampSplit,
                  bool& ampMoving, bool& active, bool& held, bool& sustained,
                  const Q23* buf, int activeLen, int chunkLen, Emit&& emit) noexcept
{
    if (! ampMoving)
    {
        const std::int32_t aHi = ampSplit.hi, aLo = ampSplit.lo;
        for (int j = 0; j < activeLen; ++j)
            emit (j, mulSplit15 (buf[j], aHi, aLo));
        return;
    }
    Q23 cur = ampSmoothedQ23;
    const std::int32_t alHi = ampAlpha.hi, alLo = ampAlpha.lo;
    Coeff15 sp = ampSplit;
    bool mob = true;
    auto stepAmp = [ampTargetQ23, alHi, alLo] (Q23 c) noexcept -> Q23
    {
        const Q23 diff = ampTargetQ23 - c;
        if (diff == 0)
            return c;
        Q23 step = mulSplit15 (diff, alHi, alLo);
        if (step == 0)
            step = diff > 0 ? 1 : -1;
        return sat24 (c + step);
    };
    for (int j = 0; j < activeLen; ++j)
    {
        if (mob)
        {
            const Q23 nextAmp = stepAmp (cur);
            if (nextAmp == cur)
                mob = false;
            else
            {
                cur = nextAmp;
                sp = splitCoeff15 (cur);
            }
        }
        emit (j, mulSplit15 (buf[j], sp.hi, sp.lo));
    }
    if (activeLen < chunkLen)
    {
        cur = stepAmp (cur);
        sp = splitCoeff15 (cur);
        active = held = sustained = false;
    }
    ampSmoothedQ23 = cur;
    ampSplit = sp;
    ampMoving = mob;
}

struct EnvLfoFlags
{
    bool ampActive, ampEdge;
    bool filtActive, filtEdge;
    bool filtUseEnvSpeed;
};

EnvLfoFlags envLfoFlags (const Patch& p, bool lfoEdge, double modWheel) noexcept
{
    const bool ampLfo1 = p.pan == PanMode::Off && p.ampLfo != 0;
    const bool ampLfo2 = p.lfo2.amp != 0 && modWheel > 0.0;
    const bool filtLfo1 = p.filter.lfoDepth != 0;
    const bool filtLfo2 = p.lfo2.filter != 0;
    return {
        ampLfo1 || ampLfo2,
        ampLfo1 && lfoEdge,
        filtLfo1 || filtLfo2,
        filtLfo1 && lfoEdge,
        p.filter.envDepth != 0
    };
}
} // namespace

void Engine::prepare (double hostRate, std::uint32_t seed, bool dualCapable)
{
    seed_ = seed;
    const double safeRate = protocodus::dsp::math::IsFinite (hostRate) ? std::clamp (hostRate, 8000.0, 384000.0) : 44100.0;
    hostRate_ = safeRate;
    dualCapable_ = dualCapable;
    resampler_.prepare (safeRate);
    volAlpha_ = protocodus::dsp::control::BatchGlide::CoefficientForSamples (0.005 * safeRate);
    output_.prepare (OutputNode::Rack);
    partOutput_[0].prepare (OutputNode::Rack);
    partOutput_[1].prepare (OutputNode::Rack);
    for (Voice& v : voices_)
        v.oscillators.prepare();
    parts_[0].delay.prepare();
    if (dualCapable)
    {
        parts_[1].delay.prepare();
        partResampler_[0].prepare (safeRate);
        partResampler_[1].prepare (safeRate);
    }
    setPatch (Part::Upper, parts_[0].patch);
    setPatch (Part::Lower, parts_[1].patch);
    reset();
}

void Engine::reset() noexcept
{
    random_ = Random (seed_);
    for (Voice& v : voices_)
    {
        v.active = v.held = v.sustained = false;
        v.detune = v.unisonPan = v.portaDelta = 0.0;
        v.portaRemain = 0;
        v.fadePhase = 16384;
        v.qSnapTicks = 0;
        v.ampEnv.reset();
        v.filterEnv.reset();
        v.pitchEnv.reset();
        v.oscillators.reset();
        v.filter.reset();
        v.ampBaseQ22 = v.ampTargetQ23 = v.ampSmoothedQ23 = 0;
        v.ampAlpha = splitCoeff15 (mapping::envSmootherAlphaQ23 (11));
        v.ampSplit = {};
        v.ampMoving = false;
    }
    std::uint32_t partSeed = seed_ * 31u + 17u;
    for (PartState& s : parts_)
    {
        s.lfoRandom = Random (partSeed++);
        s.keyCount = 0;
        s.lfo1Phase32 = 0u;
        s.lfo2Phase = 0;
        s.lfoHeld = s.lfo1 = s.lfo2 = 0.0;
        s.effAmpLfo = s.patch.ampLfo;
        s.lastPitch = 60.0;
        s.hasPlayed = false;
        s.lfoEdge = false;
        s.panLQ23 = s.panTargetLQ23 = PartState::kPanCenterQ23;
        s.panRQ23 = s.panTargetRQ23 = PartState::kPanCenterQ23;
        s.panLSplit = splitCoeff15 (s.panLQ23);
        s.panRSplit = splitCoeff15 (s.panRQ23);
        s.spreadQ23 = s.spreadTargetQ23 = 0;
        s.patchGainQ20 = PartState::kGainUnitQ20 << std::clamp (s.patch.patchGain, 0, 2);
        s.stereoActive = false;
        s.tone.reset();
        s.toneR.reset();
        s.delay.reset();
        s.chorus.reset();
        s.chorus.setMonoOutput (monoOutput_);
    }
    output_.reset();
    resampler_.reset();
    for (int i = 0; i < 2; ++i)
    {
        partOutput_[static_cast<std::size_t> (i)].reset();
        partResampler_[static_cast<std::size_t> (i)].reset();
        partOutConnected_[static_cast<std::size_t> (i)] = false;
    }
    arp_.reset (seed_ ^ 0xA2B1u);
    arp_.setTempo (tempo_);
    bend_ = mod_ = aftertouch_ = 0.0;
    volCur_ = volume_;
    contModTarget_ = {};
    contModCur_ = {};
    contModActive_ = false;
    contModMoving_ = false;
    pendingMode_ = mode_;
    pendingSinglePart_ = singlePart_;
    pendingVoiceAssign_ = voiceAssign_;
    arpPlayingVel_ = 100;
    modeFadeState_ = ModeFadeState::Idle;
    modeFade_ = 128;
    wasIdle_ = false;
    sustain_ = false;
    everTriggered_ = false;
    order_ = 0;
    untilControl_ = kEnvelopeInterval;
    silentTicks_ = 0;
}

Engine::Span Engine::span (int part) const noexcept
{
    if (mode_ != KeyMode::Single)
    {
        static constexpr std::array<int, 5> kUpperCounts { 2, 3, 4, 5, 6 };
        const int u = kUpperCounts[static_cast<std::size_t> (std::clamp (static_cast<int> (voiceAssign_), 0, 4))];
        return part == 0 ? Span { 0, u } : Span { u, maxVoices - u };
    }
    return { 0, part == static_cast<int> (singlePart_) ? maxVoices : 0 };
}

void Engine::setMode (KeyMode mode) noexcept
{
    if (mode != KeyMode::Single)
        parts_[1].delay.ensurePrepared();
    if (mode == pendingMode_ && modeFadeState_ != ModeFadeState::Idle)
        return;
    if (mode == mode_ && modeFadeState_ == ModeFadeState::Idle)
        return;
    pendingMode_ = mode;
    if (! everTriggered_ || (activeVoices() == 0 && ! arp_.active()))
    {
        mode_ = mode;
        modeFadeState_ = ModeFadeState::Idle;
        modeFade_ = 128;
        if (everTriggered_)
            silentTicks_ = 0;
        for (Voice& v : voices_)
        {
            v.active = v.held = v.sustained = false;
            v.ampEnv.reset();
            v.filterEnv.reset();
            v.pitchEnv.reset();
        }
        for (PartState& s : parts_)
            s.keyCount = 0;
        for (int part = firstPart(); part < endPart(); ++part)
            applyUnisonVoiceParams (part);
        return;
    }
    silentTicks_ = 0;
    modeFadeState_ = ModeFadeState::FadeOut;
}

void Engine::setActivePart (Part part) noexcept
{
    if (part == Part::Lower)
        parts_[1].delay.ensurePrepared();
    if (part == pendingSinglePart_ && modeFadeState_ != ModeFadeState::Idle)
        return;
    if (part == singlePart_ && modeFadeState_ == ModeFadeState::Idle)
        return;
    pendingSinglePart_ = part;
    if (mode_ != KeyMode::Single && pendingMode_ != KeyMode::Single)
    {
        singlePart_ = part;
        return;
    }
    if (! everTriggered_ || (activeVoices() == 0 && ! arp_.active()))
    {
        singlePart_ = part;
        if (modeFadeState_ == ModeFadeState::Idle)
        {
            if (everTriggered_)
                silentTicks_ = 0;
            for (Voice& v : voices_)
            {
                v.active = v.held = v.sustained = false;
                v.ampEnv.reset();
                v.filterEnv.reset();
                v.pitchEnv.reset();
            }
            for (PartState& s : parts_)
                s.keyCount = 0;
            applyUnisonVoiceParams (static_cast<int> (singlePart_));
        }
        return;
    }
    silentTicks_ = 0;
    modeFadeState_ = ModeFadeState::FadeOut;
}

int Engine::arpMaskForNote (int note) const noexcept
{
    if (mode_ == KeyMode::Single)
        return 1 << static_cast<int> (singlePart_);
    if (mode_ == KeyMode::Split && arpDest_ == ArpDestination::Both)
        return (note >= splitPoint_) ? 1 : 2;
    return arpDest_ == ArpDestination::Both ? 3
         : (arpDest_ == ArpDestination::Upper ? 1 : 2);
}

void Engine::retargetPlayingArp (int oldMask) noexcept
{
    if (! arp_.active() || modeFadeState_ == ModeFadeState::FadeOut)
        return;
    const int note = arp_.playingNote();
    if (note < 0)
        return;
    const int newMask = arpMaskForNote (note);
    if (newMask == oldMask)
        return;
    const int removed = oldMask & ~newMask;
    const int added = newMask & ~oldMask;
    if (removed != 0)
        voiceNoteOff (note, false, removed);
    if (added != 0)
    {
        silentTicks_ = 0;
        voiceNoteOn (note, arpPlayingVel_, added);
    }
}

void Engine::setSplitPoint (int note) noexcept
{
    const int clamped = std::clamp (note, 0, 127);
    if (clamped == splitPoint_)
        return;
    const int notePlaying = arp_.playingNote();
    const int oldMask = notePlaying >= 0 ? arpMaskForNote (notePlaying) : 0;
    splitPoint_ = clamped;
    if (notePlaying >= 0)
        retargetPlayingArp (oldMask);
}

void Engine::setPartDetune (int cents) noexcept
{
    const int c = std::clamp (cents, -50, 50);
    if (c == partDetune_)
        return;
    partDetune_ = c;
    if (mode_ != KeyMode::Single)
        refreshVoices();
}

void Engine::setVoiceAssign (VoiceAssign assign) noexcept
{
    if (assign == pendingVoiceAssign_ && modeFadeState_ != ModeFadeState::Idle)
        return;
    if (assign == voiceAssign_ && modeFadeState_ == ModeFadeState::Idle)
        return;
    pendingVoiceAssign_ = assign;
    if ((mode_ == KeyMode::Single && pendingMode_ == KeyMode::Single)
        || ! everTriggered_ || (activeVoices() == 0 && ! arp_.active()))
    {
        voiceAssign_ = assign;
        if (mode_ != KeyMode::Single)
        {
            applyUnisonVoiceParams (0);
            applyUnisonVoiceParams (1);
        }
        return;
    }
    silentTicks_ = 0;
    modeFadeState_ = ModeFadeState::FadeOut;
}

void Engine::setArpDestination (ArpDestination dest) noexcept
{
    if (dest == arpDest_)
        return;
    const int notePlaying = arp_.playingNote();
    const int oldMask = notePlaying >= 0 ? arpMaskForNote (notePlaying) : 0;
    arpDest_ = dest;
    if (notePlaying >= 0)
        retargetPlayingArp (oldMask);
}

void Engine::setMonoOutput (bool mono) noexcept
{
    monoOutput_ = mono;
    for (PartState& s : parts_)
        s.chorus.setMonoOutput (mono);
}

void Engine::setTransport (bool playing, double beatPos) noexcept
{
    const bool wasPlaying = transportPlaying_;
    transportPlaying_ = playing;
    if (wasPlaying && ! playing && parts_[0].patch.arp.on && parts_[0].patch.arp.hold)
    {
        const int offNote = arp_.releaseHold();
        if (offNote >= 0)
            voiceNoteOff (offNote, false);
    }
    if (playing && ! wasPlaying)
    {
        for (int part = firstPart(); part < endPart(); ++part)
        {
            PartState& s = parts_[static_cast<std::size_t> (part)];
            if (s.patch.lfo1.sync && ! s.patch.lfo1.retrig)
            {
                const int r = std::clamp (s.patch.lfo1.rate, 0, 127);
                const int divIdx = (r * static_cast<int> (mapping::lfo1SyncBeats.size())) / 128;
                const double lfoBeats = mapping::lfo1SyncBeats[static_cast<std::size_t> (divIdx)];
                const double b = (protocodus::dsp::math::IsFinite (beatPos) && beatPos > 0.0) ? beatPos : 0.0;
                const double cycles = b / lfoBeats;
                double cyclePos = protocodus::dsp::math::IsFinite (cycles)
                    ? (b - lfoBeats * protocodus::dsp::math::Floor (cycles)) / lfoBeats
                    : 0.0;
                if (! protocodus::dsp::math::IsFinite (cyclePos))
                    cyclePos = 0.0;
                if (cyclePos < 0.0)
                    cyclePos += 1.0;
                if (cyclePos >= 1.0)
                    cyclePos -= 1.0;
                cyclePos = std::clamp (cyclePos, 0.0, 0.999999999);
                s.lfo1Phase32 = static_cast<std::uint32_t> (cyclePos * 4294967296.0);
                evaluateLfo1 (s, false, false, s.lfo1Phase32);
                updatePartPan (s);
            }
        }
    }
}

void Engine::setContinuousMod (const ContinuousMod& mod) noexcept
{
    auto clampMod = [] (double v, double lo, double hi, double fallback) noexcept
    {
        return protocodus::dsp::math::IsFinite (v) ? std::clamp (v, lo, hi) : fallback;
    };
    contModTarget_.cutoff = clampMod (mod.cutoff, -1.0, 1.0, 0.0);
    contModTarget_.resonance = clampMod (mod.resonance, -1.0, 1.0, 0.0);
    contModTarget_.osc1Ctrl1 = clampMod (mod.osc1Ctrl1, -1.0, 1.0, 0.0);
    contModTarget_.osc1Ctrl2 = clampMod (mod.osc1Ctrl2, -1.0, 1.0, 0.0);
    contModTarget_.xmod = clampMod (mod.xmod, -1.0, 1.0, 0.0);
    contModTarget_.balance = clampMod (mod.balance, -1.0, 1.0, 0.0);
    contModTarget_.lfo1Rate = clampMod (mod.lfo1Rate, -1.0, 1.0, 0.0);
    contModTarget_.level = clampMod (mod.level, 0.0, 1.0, 1.0);
    contModTarget_.levelActive = mod.levelActive;

    const bool anyTarget = contModTarget_.cutoff != 0.0 || contModTarget_.resonance != 0.0
                           || contModTarget_.osc1Ctrl1 != 0.0 || contModTarget_.osc1Ctrl2 != 0.0
                           || contModTarget_.xmod != 0.0 || contModTarget_.balance != 0.0
                           || contModTarget_.lfo1Rate != 0.0 || contModTarget_.levelActive;
    contModMoving_ = contModCur_.cutoff != contModTarget_.cutoff
                     || contModCur_.resonance != contModTarget_.resonance
                     || contModCur_.osc1Ctrl1 != contModTarget_.osc1Ctrl1
                     || contModCur_.osc1Ctrl2 != contModTarget_.osc1Ctrl2
                     || contModCur_.xmod != contModTarget_.xmod
                     || contModCur_.balance != contModTarget_.balance
                     || contModCur_.lfo1Rate != contModTarget_.lfo1Rate
                     || contModCur_.level != contModTarget_.level
                     || contModCur_.levelActive != contModTarget_.levelActive;
    if (! everTriggered_ || (activeVoices() == 0 && ! contModActive_))
    {
        contModCur_ = contModTarget_;
        contModMoving_ = false;
        contModActive_ = anyTarget;
        for (int part = firstPart(); part < endPart(); ++part)
        {
            PartState& s = parts_[static_cast<std::size_t> (part)];
            s.lfo1Step32 = contModActive_
                ? mapping::lfo1Step32Continuous (s.patch.lfo1.rate + contModCur_.lfo1Rate * 127.0, s.patch.lfo1.sync, tempo_)
                : mapping::lfo1Step32 (s.patch.lfo1.rate, s.patch.lfo1.sync, tempo_);
        }
        return;
    }
    if (contModMoving_ || anyTarget)
        contModActive_ = true;
}

Patch withVelocity (const Patch& patch, double velocity) noexcept
{
    const VelocityMatrix& m = patch.velocityMatrix;
    if (! m.on)
        return patch;
    Patch p = patch;
    const int vIdx = std::clamp (static_cast<int> (protocodus::dsp::math::Lround (velocity * 127.0)), 0, 127);
    const int scale = mapping::velocityMatrixFactor (vIdx);
    const auto add = [scale] (int& value, int depth, int lo, int hi)
    {
        if (depth != 0)
            value = std::clamp (value + ((depth * scale) >> 7), lo, hi);
    };
    const auto addDepth = [scale] (int& value, int depth)
    {
        if (depth == 0)
            return;
        const int raw = value + ((depth * scale) >> 7);
        if (value < 0)
            value = std::clamp (raw, -64, 0);
        else if (value > 0)
            value = std::clamp (raw, 0, 63);
        else
            value = std::clamp (raw, -64, 63);
    };
    add (p.lfo1.rate, m.lfo1Rate, 0, 127);
    add (p.lfo1.fade, m.lfo1Fade, 0, 127);
    add (p.lfo2.rate, m.lfo2Rate, 0, 127);
    add (p.xmod, m.xmod, 0, 127);
    add (p.balance, m.balance, -64, 63);
    addDepth (p.pitchLfo, m.pitchLfo);
    addDepth (p.lfo2.pitch, m.pitchLfo2);
    addDepth (p.pitchEnvDepth, m.pitchEnvDepth);
    add (p.pitchAttack, m.pitchAttack, 0, 127);
    add (p.pitchDecay, m.pitchDecay, 0, 127);
    add (p.osc1.ctrl1, m.osc1Ctrl1, 0, 127);
    add (p.osc1.ctrl2, m.osc1Ctrl2, 0, 127);
    add (p.osc2.range, m.osc2Range, -25, 25);
    add (p.osc2.fine, m.osc2Fine, -50, 50);
    add (p.osc2.pulseWidth, m.osc2Ctrl1, 0, 127);
    add (p.osc2.pwmDepth, m.osc2Ctrl2, 0, 127);
    add (p.filter.cutoff, m.cutoff, 0, 127);
    add (p.filter.resonance, m.resonance, 0, 127);
    add (p.filter.keyFollow, m.keyFollow, -64, 63);
    addDepth (p.filter.lfoDepth, m.filterLfo);
    addDepth (p.lfo2.filter, m.filterLfo2);
    addDepth (p.filter.envDepth, m.envDepth);
    add (p.filter.env.attack, m.filterAttack, 0, 127);
    add (p.filter.env.decay, m.filterDecay, 0, 127);
    add (p.filter.env.sustain, m.filterSustain, 0, 127);
    add (p.filter.env.release, m.filterRelease, 0, 127);
    add (p.level, m.level, 0, 127);
    if (p.pan == PanMode::Off)
        addDepth (p.ampLfo, m.ampLfo);
    else
        add (p.ampLfo, m.ampLfo, -64, 63);
    addDepth (p.lfo2.amp, m.ampLfo2);
    add (p.amp.attack, m.ampAttack, 0, 127);
    add (p.amp.decay, m.ampDecay, 0, 127);
    add (p.amp.sustain, m.ampSustain, 0, 127);
    add (p.amp.release, m.ampRelease, 0, 127);
    add (p.effects.bass, m.bass, -64, 63);
    add (p.effects.treble, m.treble, -64, 63);
    add (p.effects.chorus, m.multiFx, 0, 127);
    add (p.effects.delayTime, m.delayTime, 0, 127);
    add (p.effects.feedback, m.delayFeedback, 0, 127);
    add (p.effects.delay, m.delayLevel, 0, 127);
    add (p.portamentoTime, m.portamento, 0, 127);
    return p;
}

void Engine::updatePartPan (PartState& s) noexcept
{
    if (s.patch.pan == PanMode::Off)
    {
        s.panTargetLQ23 = s.panTargetRQ23 = PartState::kPanCenterQ23;
    }
    else if (s.patch.pan == PanMode::Manual)
    {
        const int idx = std::clamp (s.effAmpLfo + 64, 0, 127);
        s.panTargetLQ23 = static_cast<Q23> (mapping::panLeftTable[static_cast<std::size_t> (idx)]) << 8;
        s.panTargetRQ23 = static_cast<Q23> (mapping::panRightTable[static_cast<std::size_t> (idx)]) << 8;
    }
    else
    {
        const Stereo gains = mapping::panGains (mapping::ampLfoDepth (s.effAmpLfo) * s.lfo1);
        s.panTargetLQ23 = toQ23 (gains.l);
        s.panTargetRQ23 = toQ23 (gains.r);
    }
}

void Engine::applyUnisonVoiceParams (int part) noexcept
{
    const PartState& s = parts_[static_cast<std::size_t> (part)];
    const Span range = span (part);
    for (int i = range.first; i < range.first + range.count; ++i)
    {
        Voice& v = voices_[static_cast<std::size_t> (i)];
        const int localIdx = i - range.first;
        if (monoUnison (s.patch))
        {
            v.detune = range.count > 1
                ? s.patch.unisonDetune * unisonStackDetune (localIdx, range.count) / 100.0
                : 0.0;
            v.unisonPan = unisonStackPan (localIdx, range.count);
        }
        else if (polyUnison (s.patch))
        {
            const double sign = (localIdx & 1) == 0 ? -1.0 : 1.0;
            v.detune = sign * 0.5 * s.patch.unisonDetune / 100.0;
            v.unisonPan = sign;
        }
        else
        {
            v.detune = 0.0;
            v.unisonPan = 0.0;
        }
    }
}

void Engine::setPatch (Part which, const Patch& patch) noexcept
{
    if (everTriggered_)
        silentTicks_ = 0;
    const int part = static_cast<int> (which);
    PartState& s = parts_[static_cast<std::size_t> (part)];
    const bool prevArpOn = parts_[0].patch.arp.on;
    const bool becameMono = monophonic (patch)
                            && (! monophonic (s.patch) || monoUnison (patch) != monoUnison (s.patch));
    s.patch = patch;
    const Voice* activeV = patch.velocityMatrix.on ? latestActiveVoice (part) : nullptr;
    const Patch fxPatch = activeV != nullptr ? withVelocity (patch, activeV->velocity) : patch;
    s.lfo1Step32 = contModActive_
        ? mapping::lfo1Step32Continuous (fxPatch.lfo1.rate + contModCur_.lfo1Rate * 127.0, fxPatch.lfo1.sync, tempo_)
        : mapping::lfo1Step32 (fxPatch.lfo1.rate, fxPatch.lfo1.sync, tempo_);
    s.lfo2Step = mapping::lfo2RateTable[static_cast<std::size_t> (std::clamp (fxPatch.lfo2.rate, 0, 127))];
    s.effAmpLfo = fxPatch.ampLfo;
    const EffectParams& fx = fxPatch.effects;
    s.tone.configure (fx.bass, fx.treble);
    s.toneR.configure (fx.bass, fx.treble);
    s.delay.configure (fx.delayType, fx.delayTime, fx.feedback, fx.delay, fx.delaySync, tempo_);
    s.chorus.configure (fx.chorusType, fx.chorus);
    s.spreadTargetQ23 = unisonEnabled (patch) ? toQ23 (std::clamp (patch.unisonSpread, 0, 100) / 100.0) : 0;
    updatePartPan (s);
    if (! s.hasPlayed)
    {
        s.tone.snap();
        s.toneR.snap();
        s.delay.snap();
        s.chorus.snap();
        s.spreadQ23 = s.spreadTargetQ23;
        s.patchGainQ20 = PartState::kGainUnitQ20 << std::clamp (patch.patchGain, 0, 2);
        s.stereoActive = s.spreadQ23 != 0;
        if (patch.pan == PanMode::Off || patch.pan == PanMode::Manual)
        {
            s.panLQ23 = s.panTargetLQ23;
            s.panRQ23 = s.panTargetRQ23;
            s.panLSplit = splitCoeff15 (s.panLQ23);
            s.panRSplit = splitCoeff15 (s.panRQ23);
        }
    }

    applyUnisonVoiceParams (part);
    const Span range = span (part);
    for (int i = range.first; i < range.first + range.count; ++i)
    {
        Voice& v = voices_[static_cast<std::size_t> (i)];
        v.patch = withVelocity (patch, v.velocity);
        const Patch& vp = v.patch;
        v.ampEnv.configure (vp.amp.attack, vp.amp.decay, mapping::ampSustain (vp.amp.sustain), vp.amp.release);
        v.filterEnv.configure (vp.filter.env.attack, vp.filter.env.decay,
                               mapping::filterSustain (vp.filter.env.sustain), vp.filter.env.release);
        v.pitchEnv.configure (vp.pitchAttack, vp.pitchDecay, 0.0, vp.pitchDecay);
        const int localIdx = i - range.first;
        if (becameMono && localIdx >= (monoUnison (patch) ? range.count : 1))
            release (v, part);
        if (v.active)
            controlVoice (v, part, false, contModActive_);
    }

    if (part == 0)
    {
        arp_.configure (patch.arp, sustain_);
        if (prevArpOn && ! patch.arp.on)
        {
            if (arp_.playingNote() >= 0)
                voiceNoteOff (arp_.playingNote(), false);
            arp_.clear();
        }
        else if (! prevArpOn && patch.arp.on)
        {
            std::array<HeldNote, 128> savedKeys {};
            int savedCount = 0;
            for (int pIdx = firstPart(); pIdx < endPart(); ++pIdx)
            {
                const PartState& ps = parts_[static_cast<std::size_t> (pIdx)];
                for (int i = 0; i < ps.keyCount; ++i)
                {
                    const HeldNote hn = ps.keys[static_cast<std::size_t> (i)];
                    bool seen = false;
                    for (int j = 0; j < savedCount; ++j)
                        if (savedKeys[static_cast<std::size_t> (j)].note == hn.note) { seen = true; break; }
                    if (! seen && savedCount < 128)
                        savedKeys[static_cast<std::size_t> (savedCount++)] = hn;
                }
            }
            for (int i = 0; i < savedCount; ++i)
                voiceNoteOff (savedKeys[static_cast<std::size_t> (i)].note, false);
            for (int i = 0; i < savedCount; ++i)
            {
                const HeldNote hn = savedKeys[static_cast<std::size_t> (i)];
                arp_.seedHeld (hn.note, hn.velocity);
            }
            if (savedCount > 0)
            {
                everTriggered_ = true;
                silentTicks_ = 0;
            }
        }
        else if (patch.arp.on && arp_.count() == 0 && arp_.playingNote() >= 0)
        {
            voiceNoteOff (arp_.playingNote(), false);
            arp_.clearPlayingNote();
        }
    }
}

void Engine::release (Voice& v, int part) noexcept
{
    v.held = v.sustained = false;
    v.ampEnv.release();
    v.filterEnv.release();
    v.pitchEnv.release();
    if (v.active)
        controlVoice (v, part, false, contModActive_);
}

void Engine::trigger (Voice& v, int part, int note, int velocity, bool retrigger, bool mayGlide) noexcept
{
    PartState& s = parts_[static_cast<std::size_t> (part)];
    const bool fresh = ! v.active;
    const bool start = fresh || retrigger;
    if (start)
    {
        v.patch = withVelocity (s.patch, velocity / 127.0);
        if (s.patch.velocityMatrix.on)
        {
            const EffectParams& fx = v.patch.effects;
            s.tone.configure (fx.bass, fx.treble);
            s.toneR.configure (fx.bass, fx.treble);
            s.delay.configure (fx.delayType, fx.delayTime, fx.feedback, fx.delay, fx.delaySync, tempo_);
            s.chorus.configure (fx.chorusType, fx.chorus);
            s.lfo1Step32 = mapping::lfo1Step32 (v.patch.lfo1.rate, v.patch.lfo1.sync, tempo_);
            s.lfo2Step = mapping::lfo2RateTable[static_cast<std::size_t> (std::clamp (v.patch.lfo2.rate, 0, 127))];
            s.effAmpLfo = v.patch.ampLfo;
            if (s.patch.pan == PanMode::Manual)
            {
                const int idx = std::clamp (s.effAmpLfo + 64, 0, 127);
                s.panTargetLQ23 = static_cast<Q23> (mapping::panLeftTable[static_cast<std::size_t> (idx)]) << 8;
                s.panTargetRQ23 = static_cast<Q23> (mapping::panRightTable[static_cast<std::size_t> (idx)]) << 8;
            }
        }
    }
    const Patch& p = v.patch;
    v.note = note;
    v.order = ++order_;
    v.held = true;
    v.sustained = false;
    v.target = note;
    if (! (p.portamento && mayGlide))
    {
        v.pitch = note;
        v.portaDelta = 0.0;
        v.portaRemain = 0;
    }
    else
    {
        if (fresh || ! monophonic (p))
            v.pitch = s.lastPitch;
        v.portaDelta = v.pitch - v.target;
        if (p.portamentoTime <= 0)
        {
            v.pitch = note;
            v.portaDelta = 0.0;
            v.portaRemain = 0;
        }
        else
        {
            v.portaRemain = 8192;
        }
    }
    if (! start)
    {
        controlVoice (v, part, false);
        return;
    }

    v.velocity = velocity / 127.0;
    const auto fadeIdx = static_cast<std::size_t> (std::clamp (p.lfo1.fade, 0, 127));
    v.fadePhase = std::min (16384, static_cast<int> (mapping::fadeRateTable[fadeIdx]));
    v.qSnapTicks = fresh ? 1 : 0;
    if (fresh)
    {
        v.filter.reset();
        v.ampBaseQ22 = v.ampTargetQ23 = v.ampSmoothedQ23 = 0;
        v.ampAlpha = splitCoeff15 (mapping::envSmootherAlphaQ23 (11));
        v.ampSplit = {};
        v.ampMoving = false;
        v.ampEnv.reset();
        v.filterEnv.reset();
        v.pitchEnv.reset();
    }
    const EnvLfoFlags flags = envLfoFlags (p, s.lfoEdge, effectiveModWheel (p, mod_, aftertouch_));
    v.ampEnv.configure (p.amp.attack, p.amp.decay, mapping::ampSustain (p.amp.sustain), p.amp.release);
    v.ampEnv.trigger (flags.ampActive, flags.ampEdge, true);
    v.filterEnv.configure (p.filter.env.attack, p.filter.env.decay,
                           mapping::filterSustain (p.filter.env.sustain), p.filter.env.release);
    v.filterEnv.trigger (flags.filtActive, flags.filtEdge, flags.filtUseEnvSpeed);
    v.pitchEnv.configure (p.pitchAttack, p.pitchDecay, 0.0, p.pitchDecay);
    v.pitchEnv.trigger();

    if (fresh || ! monophonic (p))
        v.oscillators.trigger (random_, p.osc1.wave, fresh, ! (p.portamento && mayGlide));
    v.active = true;
    controlVoice (v, part, false, contModActive_);
}

void Engine::startMono (int part, int note, int velocity, bool retrigger) noexcept
{
    const PartState& s = parts_[static_cast<std::size_t> (part)];
    const Span range = span (part);
    const int count = monoUnison (s.patch) ? range.count : 1;
    applyUnisonVoiceParams (part);
    for (int i = 0; i < range.count; ++i)
    {
        Voice& v = voices_[static_cast<std::size_t> (range.first + i)];
        if (i < count)
        {
            const bool mayGlide = s.hasPlayed && (! s.patch.legato || ! retrigger);
            trigger (v, part, note, velocity, retrigger, mayGlide);
        }
        else if (v.held || v.sustained)
            release (v, part);
    }
}

void Engine::startPart (int part, int note, int velocity) noexcept
{
    PartState& s = parts_[static_cast<std::size_t> (part)];
    const bool overlapping = s.keyCount > 0;
    if (s.patch.lfo1.retrig && ! (monophonic (s.patch) && s.patch.legato && overlapping))
    {
        s.lfo1Phase32 = 0u;
        if (s.patch.lfo1.wave == LfoWave::SampleHold)
            s.lfoHeld = s.lfoRandom.Bipolar();
        evaluateLfo1 (s, false, false, s.lfo1Phase32);
        updatePartPan (s);
    }
    int kept = 0;
    for (int i = 0; i < s.keyCount; ++i)
        if (s.keys[static_cast<std::size_t> (i)].note != note)
            s.keys[static_cast<std::size_t> (kept++)] = s.keys[static_cast<std::size_t> (i)];
    s.keys[static_cast<std::size_t> (kept++)] = { note, velocity };
    s.keyCount = kept;

    if (monophonic (s.patch))
    {
        startMono (part, note, velocity, ! (s.patch.legato && overlapping));
    }
    else if (const Span range = span (part); polyUnison (s.patch) && range.count >= 2)
    {
        const int pairs = range.count / 2;
        int bestPair = -1;
        int bestClass = 4;
        std::uint64_t bestOrder = 0;
        for (int pIdx = 0; pIdx < pairs; ++pIdx)
        {
            const Voice& vA = voices_[static_cast<std::size_t> (range.first + 2 * pIdx)];
            const Voice& vB = voices_[static_cast<std::size_t> (range.first + 2 * pIdx + 1)];
            const int kind = ((vA.active && vA.note == note) && (vB.active && vB.note == note)) ? 0
                           : (! vA.active && ! vB.active) ? 1
                           : (! vA.held && ! vB.held) ? 2 : 3;
            const std::uint64_t pairOrder = std::min (vA.order, vB.order);
            if (kind < bestClass || (kind == bestClass && bestPair >= 0 && pairOrder < bestOrder))
            {
                bestClass = kind;
                bestPair = pIdx;
                bestOrder = pairOrder;
            }
        }
        if (bestPair >= 0)
        {
            Voice& vA = voices_[static_cast<std::size_t> (range.first + 2 * bestPair)];
            Voice& vB = voices_[static_cast<std::size_t> (range.first + 2 * bestPair + 1)];
            vA.detune = -0.5 * s.patch.unisonDetune / 100.0;
            vA.unisonPan = -1.0;
            vB.detune = 0.5 * s.patch.unisonDetune / 100.0;
            vB.unisonPan = 1.0;
            trigger (vA, part, note, velocity, true, s.hasPlayed);
            trigger (vB, part, note, velocity, true, s.hasPlayed);
        }
    }
    else
    {
        Voice* chosen = nullptr;
        int bestClass = 4;
        for (int i = range.first; i < range.first + range.count; ++i)
        {
            Voice& v = voices_[static_cast<std::size_t> (i)];
            const int kind = v.active && v.note == note ? 0 : ! v.active ? 1 : ! v.held ? 2 : 3;
            if (kind < bestClass || (kind == bestClass && chosen != nullptr && v.order < chosen->order))
            {
                bestClass = kind;
                chosen = &v;
            }
        }
        if (chosen != nullptr)
        {
            chosen->detune = 0.0;
            chosen->unisonPan = 0.0;
            trigger (*chosen, part, note, velocity, true, s.hasPlayed);
        }
    }
    s.lastPitch = note;
    s.hasPlayed = true;
}

void Engine::voiceNoteOn (int note, int velocity, int partMask) noexcept
{
    for (int part = firstPart(); part < endPart(); ++part)
        if ((partMask & (1 << part)) != 0)
            startPart (part, note, velocity);
}

void Engine::voiceNoteOff (int note, bool obeySustain, int partMask) noexcept
{
    for (int part = firstPart(); part < endPart(); ++part)
    {
        if ((partMask & (1 << part)) == 0)
            continue;
        PartState& s = parts_[static_cast<std::size_t> (part)];
        const bool wasTop = s.keyCount > 0 && s.keys[static_cast<std::size_t> (s.keyCount - 1)].note == note;
        int kept = 0;
        for (int i = 0; i < s.keyCount; ++i)
            if (s.keys[static_cast<std::size_t> (i)].note != note)
                s.keys[static_cast<std::size_t> (kept++)] = s.keys[static_cast<std::size_t> (i)];
        s.keyCount = kept;

        if (monophonic (s.patch) && wasTop && kept > 0)
        {
            const HeldNote back = s.keys[static_cast<std::size_t> (kept - 1)];
            startMono (part, back.note, back.velocity, ! s.patch.legato);
            s.lastPitch = back.note;
            continue;
        }
        const Span range = span (part);
        for (int i = range.first; i < range.first + range.count; ++i)
        {
            Voice& v = voices_[static_cast<std::size_t> (i)];
            if (! v.held || v.note != note)
                continue;
            if (obeySustain && sustain_)
            {
                v.held = false;
                v.sustained = true;
            }
            else
                release (v, part);
        }
    }
}

void Engine::noteOn (int note, int velocity) noexcept
{
    if (note < 0 || note > 127)
        return;
    if (velocity <= 0)
    {
        noteOff (note);
        return;
    }
    everTriggered_ = true;
    silentTicks_ = 0;
    if (parts_[0].patch.arp.on)
    {
        arp_.noteOn (note, std::min (velocity, 127), sustain_);
        return;
    }
    const int mask = (mode_ == KeyMode::Split) ? (note >= splitPoint_ ? 1 : 2)
                   : (mode_ == KeyMode::Single ? (1 << static_cast<int> (singlePart_)) : 3);
    voiceNoteOn (note, std::min (velocity, 127), mask);
}

void Engine::noteOff (int note) noexcept
{
    if (parts_[0].patch.arp.on)
    {
        arp_.noteOff (note, sustain_);
        if (arp_.count() == 0 && arp_.playingNote() >= 0)
        {
            voiceNoteOff (arp_.playingNote(), false);
            arp_.clearPlayingNote();
        }
        return;
    }
    voiceNoteOff (note, true);
}

void Engine::allNotesOff() noexcept
{
    arp_.clear();
    for (int part = firstPart(); part < endPart(); ++part)
    {
        const Span range = span (part);
        for (int i = range.first; i < range.first + range.count; ++i)
            release (voices_[static_cast<std::size_t> (i)], part);
    }
    for (PartState& s : parts_)
        s.keyCount = 0;
}

void Engine::sustain (bool down) noexcept
{
    sustain_ = down;
    if (parts_[0].patch.arp.on)
    {
        arp_.setSustain (down);
        if (! down && arp_.count() == 0 && arp_.playingNote() >= 0)
        {
            voiceNoteOff (arp_.playingNote(), false);
            arp_.clearPlayingNote();
        }
        return;
    }
    if (! down)
        for (int part = firstPart(); part < endPart(); ++part)
        {
            const Span range = span (part);
            for (int i = range.first; i < range.first + range.count; ++i)
                if (Voice& v = voices_[static_cast<std::size_t> (i)]; v.sustained)
                    release (v, part);
        }
}

void Engine::setTempo (double bpm) noexcept
{
    const double clamped = protocodus::dsp::math::IsFinite (bpm) ? std::clamp (bpm, 20.0, 300.0) : 120.0;
    tempo_ = clamped;
    arp_.setTempo (tempo_);
    for (PartState& s : parts_)
    {
        const EffectParams& fx = s.patch.effects;
        if (fx.delaySync > 0)
            s.delay.configure (fx.delayType, fx.delayTime, fx.feedback, fx.delay, fx.delaySync, tempo_);
        if (s.patch.lfo1.sync)
        {
            s.lfo1Step32 = contModActive_
                ? mapping::lfo1Step32Continuous (s.patch.lfo1.rate + contModCur_.lfo1Rate * 127.0, true, tempo_)
                : mapping::lfo1Step32 (s.patch.lfo1.rate, true, tempo_);
        }
    }
}

void Engine::setTune (double cents) noexcept
{
    const double t = protocodus::dsp::math::IsFinite (cents) ? std::clamp (cents, -100.0, 100.0) / 100.0 : 0.0;
    if (t == tune_)
        return;
    tune_ = t;
    refreshVoices();
}

void Engine::pitchBend (double value) noexcept
{
    const double b = protocodus::dsp::math::IsFinite (value) ? std::clamp (value, -1.0, 1.0) : 0.0;
    if (b == bend_)
        return;
    bend_ = b;
    refreshVoices();
}

void Engine::modWheel (double value) noexcept
{
    const double m = protocodus::dsp::math::IsFinite (value) ? std::clamp (value, 0.0, 1.0) : 0.0;
    if (m == mod_)
        return;
    mod_ = m;
    refreshVoices();
}

void Engine::aftertouch (double value) noexcept
{
    const double a = protocodus::dsp::math::IsFinite (value) ? std::clamp (value, 0.0, 1.0) : 0.0;
    if (a == aftertouch_)
        return;
    aftertouch_ = a;
    refreshVoices();
}

void Engine::refreshVoices (bool cvFast) noexcept
{
    for (int part = firstPart(); part < endPart(); ++part)
    {
        const Span range = span (part);
        for (int i = range.first; i < range.first + range.count; ++i)
            if (Voice& v = voices_[static_cast<std::size_t> (i)]; v.active)
                controlVoice (v, part, false, cvFast);
    }
}

int Engine::activeVoices() const noexcept
{
    int count = 0;
    for (const Voice& v : voices_)
        count += v.active ? 1 : 0;
    return count;
}

const Engine::Voice* Engine::latestActiveVoice (int part) const noexcept
{
    const Span range = span (part);
    const Voice* best = nullptr;
    for (int i = range.first; i < range.first + range.count; ++i)
    {
        const Voice& v = voices_[static_cast<std::size_t> (i)];
        if (v.active && (best == nullptr || v.order > best->order))
            best = &v;
    }
    return best;
}

double Engine::lfo1Output() const noexcept
{
    const PartState& s = parts_[static_cast<std::size_t> (firstPart())];
    if (s.patch.lfo1.wave == LfoWave::SampleHold)
        return std::clamp (s.lfo1, -1.0, 1.0);
    const double frac = static_cast<double> (std::max (0, kEnvelopeInterval + 1 - untilControl_))
                        / static_cast<double> (kEnvelopeInterval);
    const std::uint32_t interpPhase = s.lfo1Phase32 + static_cast<std::uint32_t> (static_cast<double> (s.lfo1Step32) * frac);
    const std::uint16_t phase16 = static_cast<std::uint16_t> (interpPhase >> 16);
    double val = 0.0;
    switch (s.patch.lfo1.wave)
    {
        case LfoWave::Triangle:
        {
            const std::uint16_t shifted = static_cast<std::uint16_t> (phase16 + 0x4000u);
            const std::int32_t tri = shifted < 32768u ? (static_cast<std::int32_t> (shifted) * 2 - 32768)
                                                      : (98304 - static_cast<std::int32_t> (shifted) * 2);
            val = static_cast<double> (tri) * (1.0 / 32768.0);
            break;
        }
        case LfoWave::Saw:
            val = 1.0 - static_cast<double> (phase16) * (1.0 / 32768.0);
            break;
        case LfoWave::Square:
            val = (phase16 & 0x8000u) == 0u ? 1.0 : -1.0;
            break;
        case LfoWave::SampleHold:
            val = s.lfoHeld;
            break;
    }
    return std::clamp (val, -1.0, 1.0);
}

double Engine::lfo2Output() const noexcept
{
    const PartState& s = parts_[static_cast<std::size_t> (firstPart())];
    const double frac = static_cast<double> (std::max (0, kEnvelopeInterval + 1 - untilControl_))
                        / static_cast<double> (kEnvelopeInterval);
    const std::uint16_t interpPhase = static_cast<std::uint16_t> (
        s.lfo2Phase + static_cast<std::uint16_t> (static_cast<double> (s.lfo2Step) * frac));
    const std::uint16_t shifted = static_cast<std::uint16_t> (interpPhase + 0x4000u);
    const std::int32_t tri2 = shifted < 32768u ? (static_cast<std::int32_t> (shifted) * 2 - 32768)
                                               : (98304 - static_cast<std::int32_t> (shifted) * 2);
    return std::clamp (static_cast<double> (tri2) * (1.0 / 32768.0), -1.0, 1.0);
}

double Engine::filterEnvOutput() const noexcept
{
    const Voice* v = latestActiveVoice (firstPart());
    return v != nullptr ? std::clamp (v->filterEnv.value(), 0.0, 1.0) : 0.0;
}

double Engine::ampEnvOutput() const noexcept
{
    const Voice* v = latestActiveVoice (firstPart());
    return v != nullptr ? std::clamp (v->ampEnv.value(), 0.0, 1.0) : 0.0;
}

void Engine::controlVoice (Voice& v, int part, bool advanceTick, bool cvFast) noexcept
{
    const PartState& s = parts_[static_cast<std::size_t> (part)];
    const Patch& p = v.patch;
    const double effMod = effectiveModWheel (p, mod_, aftertouch_);
    if (advanceTick)
    {
        if (v.portaRemain > 0)
        {
            const auto portaIdx = static_cast<std::size_t> (std::clamp (p.portamentoTime, 0, 127));
            v.portaRemain = std::max (0, v.portaRemain - static_cast<int> (mapping::portamentoRate[portaIdx]));
            v.pitch = v.target + v.portaDelta * (static_cast<double> (v.portaRemain) / 8192.0);
        }
        if (v.fadePhase < 16384)
        {
            const auto fadeIdx = static_cast<std::size_t> (std::clamp (p.lfo1.fade, 0, 127));
            v.fadePhase = std::min (16384, v.fadePhase + static_cast<int> (mapping::fadeRateTable[fadeIdx]));
        }
        const EnvLfoFlags flags = envLfoFlags (p, s.lfoEdge, effMod);
        v.ampEnv.tick100Hz (flags.ampActive, flags.ampEdge, true);
        v.filterEnv.tick100Hz (flags.filtActive, flags.filtEdge, flags.filtUseEnvSpeed);
        v.pitchEnv.tick100Hz();
        if (v.qSnapTicks > 0)
            --v.qSnapTicks;
    }

    const double fade = mapping::fadeLevelFromPhase (v.fadePhase);
    const double lfo = s.lfo1 * fade;
    const double pitchEnv = p.pitchEnvDepth != 0 ? v.pitchEnv.value() : 0.0;

    const double semis = mapping::pitchLfoSemitones (p.pitchLfo) * lfo
                         + mapping::pitchEnvSemitones (p.pitchEnvDepth) * pitchEnv;
    const bool toXmod = p.destination == ModDestination::XMod;

    const double transpose = static_cast<double> (std::clamp (p.partTranspose, -24, 24));
    const double common = v.pitch + v.detune + 12.0 * std::clamp (p.oscShift, -2, 2) + transpose
                          + bend_ * (bend_ >= 0.0 ? p.bendUp : p.bendDown)
                          + effMod * mapping::pitchLfoSemitones (p.lfo2.pitch) * s.lfo2
                          + (mode_ != KeyMode::Single && part == 1 ? partDetune_ / 100.0 : 0.0) + tune_;
    const double pitch1 = common + (p.destination == ModDestination::Osc1And2 ? semis : 0.0);
    const double pitch2 = common + mapping::osc2Semitones (p.osc2) + (toXmod ? 0.0 : semis);

    OscillatorPair::Controls c;
    c.wave1 = p.osc1.wave;
    c.wave2 = p.osc2.wave;
    c.hz1 = 440.0 * protocodus::dsp::math::Exp2 ((pitch1 - 69.0) / 12.0);
    c.hz2 = 440.0 * protocodus::dsp::math::Exp2 ((pitch2 - 69.0) / 12.0);
    c.pitchSmoothShift = (v.portaRemain > 0 || (p.pitchLfo != 0 && p.pitchEnvDepth == 0 && bend_ == 0.0)) ? 8 : 6;
    c.ctrl1 = contModActive_ ? std::clamp (unit (p.osc1.ctrl1) + contModCur_.osc1Ctrl1, 0.0, 1.0) : unit (p.osc1.ctrl1);
    c.ctrl2 = contModActive_ ? std::clamp (unit (p.osc1.ctrl2) + contModCur_.osc1Ctrl2, 0.0, 1.0) : unit (p.osc1.ctrl2);
    switch (p.osc1.wave)
    {
        case Wave1::Square:
        case Wave1::TriangleMod:
        case Wave1::Saw:
        case Wave1::Triangle:
            c.ctrl1 = std::clamp (c.ctrl1 + c.ctrl2 * lfo, 0.0, 1.0);
            break;
        case Wave1::SuperSaw:
        case Wave1::Noise:
        case Wave1::FeedbackOsc:
            break;
    }
    c.width2 = std::clamp (unit (p.osc2.pulseWidth) + unit (p.osc2.pwmDepth) * lfo, 0.0, 1.0);
    c.xmod = contModActive_ ? std::clamp (unit (p.xmod) + contModCur_.xmod, 0.0, 1.0) : unit (p.xmod);
    if (toXmod)
        c.xmod = std::clamp (c.xmod + mapping::xmodModDepth (p.pitchLfo) * lfo + mapping::xmodModDepth (p.pitchEnvDepth) * pitchEnv, 0.0, 1.0);
    c.gain2 = contModActive_ ? mapping::balanceRatioContinuous (p.balance + contModCur_.balance * 127.0)
                             : mapping::balanceRatio (p.balance);
    c.gain1 = 1.0 - c.gain2;
    c.sync = p.osc2.sync;
    c.ring = p.ring;
    v.oscillators.configure (c);

    const double velUnit = (p.velocityFilter != 0 || p.velocityAmp != 0)
                               ? mapping::velocityCurveUnit (static_cast<int> (protocodus::dsp::math::Lround (v.velocity * 127.0)))
                               : v.velocity;
    const double velocityDepth = bipolar (p.velocityFilter) * (velUnit - 0.5) * 5.0;
    const double atCutoffOctaves = aftertouch_ * bipolar (p.aftertouchCutoff) * 4.0;
    const double cutoffOct = contModActive_ ? mapping::cutoffOctavesContinuous (p.filter.cutoff + contModCur_.cutoff * 127.0)
                                            : mapping::cutoffOctaves (p.filter.cutoff);
    const double octaves = cutoffOct
                           + mapping::keyFollow (p.filter.keyFollow)
                               * (v.pitch + 12.0 * std::clamp (p.oscShift, -2, 2) + transpose - 60.0) / 12.0
                           + mapping::filterEnvSemitones (p.filter.envDepth) / 12.0 * v.filterEnv.value()
                           + mapping::filterLfoSemitones (p.filter.lfoDepth) / 12.0 * lfo
                           + effMod * mapping::filterLfoSemitones (p.lfo2.filter) / 12.0 * s.lfo2
                           + velocityDepth
                           + atCutoffOctaves;
    const double fCoeff = mapping::cutoffCoefficient (octaves);
    const double res = contModActive_ ? std::clamp (unit (p.filter.resonance) + contModCur_.resonance, 0.0, 1.0)
                                      : unit (p.filter.resonance);
    const Q23 qAlphaQ23 = v.qSnapTicks > 0 ? (7 * (kQ23One >> 3)) : (cvFast ? (1 << 16) : (1 << 14));
    const Q23 filtAlpha = cvFast ? std::max (v.filterEnv.smootherAlphaQ23(), Q23 { 1 << 16 }) : v.filterEnv.smootherAlphaQ23();
    v.filter.configureQ23 (toQ23 (fCoeff), toQ23 (mapping::resonanceQHalf (res, fCoeff)),
                           p.filter.steep ? kQ23Max : toQ23 (mapping::resonance12AmpComp (res)),
                           p.filter.type, p.filter.steep, filtAlpha, qAlphaQ23);

    const double balComp = contModActive_ ? mapping::balanceAmpCompContinuous (p.balance + contModCur_.balance * 127.0)
                                          : mapping::balanceAmpComp (p.balance);
    const double lvlGain = mapping::levelCurve (p.level)
                         * (contModActive_ && contModCur_.levelActive ? contModCur_.level : 1.0);
    double ampBase = 0.5 * balComp * lvlGain * (1.0 - unit (p.velocityAmp) * (1.0 - velUnit));
    if (p.pan == PanMode::Off)
        ampBase *= std::max (0.0, 1.0 + mapping::ampLfoDepth (p.ampLfo) * lfo);
    ampBase *= std::max (0.0, 1.0 + effMod * mapping::ampLfoDepth (p.lfo2.amp) * s.lfo2);
    if (monoUnison (p))
        ampBase *= 1.0 / protocodus::dsp::math::Sqrt (static_cast<double> (span (part).count));
    else if (polyUnison (p))
        ampBase *= 1.0 / protocodus::dsp::math::Sqrt (2.0);
    v.ampBaseQ22 = toQ23 (ampBase * 0.5);
    const Q23 target23 = static_cast<Q23> ((static_cast<std::int64_t> (v.ampBaseQ22) * v.ampEnv.valueQ14()) >> 13);
    v.ampTargetQ23 = std::min (kQ23Max, target23);
    const Q23 ampAlphaQ = (cvFast && v.ampEnv.isSustain()) ? std::max (v.ampEnv.smootherAlphaQ23(), Q23 { 1 << 16 })
                                                           : v.ampEnv.smootherAlphaQ23();
    v.ampAlpha = splitCoeff15 (ampAlphaQ);
    v.ampMoving = v.ampSmoothedQ23 != v.ampTargetQ23;
}

void Engine::evaluateLfo1 (PartState& s, bool wrapped, bool halfToggle, std::uint32_t phase32) noexcept
{
    const std::uint16_t phase16 = static_cast<std::uint16_t> (phase32 >> 16);
    switch (s.patch.lfo1.wave)
    {
        case LfoWave::Triangle:
        {
            const std::uint16_t shifted = static_cast<std::uint16_t> (phase16 + 0x4000u);
            const std::int32_t tri = shifted < 32768u ? (static_cast<std::int32_t> (shifted) * 2 - 32768)
                                                      : (98304 - static_cast<std::int32_t> (shifted) * 2);
            s.lfo1 = static_cast<double> (tri) * (1.0 / 32768.0);
            s.lfoEdge = false;
            break;
        }
        case LfoWave::Saw:
            s.lfo1 = 1.0 - static_cast<double> (phase16) * (1.0 / 32768.0);
            s.lfoEdge = wrapped;
            break;
        case LfoWave::Square:
            s.lfo1 = (phase16 & 0x8000u) == 0u ? 1.0 : -1.0;
            s.lfoEdge = halfToggle;
            break;
        case LfoWave::SampleHold:
            s.lfo1 = s.lfoHeld;
            s.lfoEdge = halfToggle;
            break;
    }
}

void Engine::control() noexcept
{
    for (int part = firstPart(); part < endPart(); ++part)
    {
        PartState& s = parts_[static_cast<std::size_t> (part)];
        const std::uint32_t prevPhase = s.lfo1Phase32;
        s.lfo1Phase32 = prevPhase + s.lfo1Step32;
        const bool wrapped = s.lfo1Phase32 < prevPhase;
        const bool halfToggle = wrapped || (((prevPhase ^ s.lfo1Phase32) & 0x80000000u) != 0u);
        if (halfToggle)
            s.lfoHeld = s.lfoRandom.Bipolar();

        evaluateLfo1 (s, wrapped, halfToggle, s.lfo1Phase32);
        s.lfo2Phase = static_cast<std::uint16_t> (s.lfo2Phase + s.lfo2Step);
        const std::uint16_t lfo2Shifted = static_cast<std::uint16_t> (s.lfo2Phase + 0x4000u);
        const std::int32_t tri2 = lfo2Shifted < 32768u ? (static_cast<std::int32_t> (lfo2Shifted) * 2 - 32768)
                                                         : (98304 - static_cast<std::int32_t> (lfo2Shifted) * 2);
        s.lfo2 = static_cast<double> (tri2) * (1.0 / 32768.0);
        updatePartPan (s);

        const Span range = span (part);
        for (int i = range.first; i < range.first + range.count; ++i)
            if (Voice& v = voices_[static_cast<std::size_t> (i)]; v.active)
                controlVoice (v, part, true, contModActive_);
    }
}

void Engine::stepContinuousMod (int ticks) noexcept
{
    if (! contModMoving_ || ticks <= 0)
        return;
    const double alpha = 1.0 - protocodus::dsp::math::Exp (-static_cast<double> (ticks) / 265.0);
    bool stillMoving = false;
    auto stepField = [alpha, &stillMoving] (double& cur, double target) noexcept
    {
        const double diff = target - cur;
        if (protocodus::dsp::math::Abs (diff) < 1.0e-5)
        {
            cur = target;
            return;
        }
        cur += diff * alpha;
        stillMoving = true;
    };
    stepField (contModCur_.cutoff, contModTarget_.cutoff);
    stepField (contModCur_.resonance, contModTarget_.resonance);
    stepField (contModCur_.osc1Ctrl1, contModTarget_.osc1Ctrl1);
    stepField (contModCur_.osc1Ctrl2, contModTarget_.osc1Ctrl2);
    stepField (contModCur_.xmod, contModTarget_.xmod);
    stepField (contModCur_.balance, contModTarget_.balance);
    stepField (contModCur_.lfo1Rate, contModTarget_.lfo1Rate);
    stepField (contModCur_.level, contModTarget_.level);
    contModCur_.levelActive = contModTarget_.levelActive;
    contModMoving_ = stillMoving;
    const bool anyCur = contModCur_.cutoff != 0.0 || contModCur_.resonance != 0.0
                        || contModCur_.osc1Ctrl1 != 0.0 || contModCur_.osc1Ctrl2 != 0.0
                        || contModCur_.xmod != 0.0 || contModCur_.balance != 0.0
                        || contModCur_.lfo1Rate != 0.0 || contModCur_.levelActive;
    contModActive_ = anyCur || stillMoving;
    for (int part = firstPart(); part < endPart(); ++part)
    {
        PartState& s = parts_[static_cast<std::size_t> (part)];
        s.lfo1Step32 = contModActive_
            ? mapping::lfo1Step32Continuous (s.patch.lfo1.rate + contModCur_.lfo1Rate * 127.0, s.patch.lfo1.sync, tempo_)
            : mapping::lfo1Step32 (s.patch.lfo1.rate, s.patch.lfo1.sync, tempo_);
    }
    refreshVoices (true);
}

void Engine::renderChunk (Stereo* out, int n, Stereo* partAOut, Stereo* partBOut) noexcept
{
    Q23 voiceBuf[maxVoices][kChunkSize];
    std::int32_t partL[2][kChunkSize] {};
    std::int32_t partR[2][kChunkSize] {};

    bool anyActiveInChunk = false;
    for (int part = firstPart(); part < endPart(); ++part)
    {
        PartState& s = parts_[static_cast<std::size_t> (part)];
        const Span range = span (part);

        int fullIdx[maxVoices];
        int fullCount = 0;
        int tailIdx[maxVoices];
        int tailLen[maxVoices];
        int tailCount = 0;

        for (int i = range.first; i < range.first + range.count; ++i)
        {
            Voice& v = voices_[static_cast<std::size_t> (i)];
            if (! v.active)
                continue;
            const bool envIdle = v.ampEnv.idle();
            if (! envIdle)
            {
                anyActiveInChunk = true;
                fullIdx[fullCount++] = i;
                continue;
            }
            if (! v.ampMoving)
            {
                if (v.ampSmoothedQ23 <= 8)
                {
                    v.active = v.held = v.sustained = false;
                }
                else
                {
                    anyActiveInChunk = true;
                    tailIdx[tailCount] = i;
                    tailLen[tailCount] = n;
                    ++tailCount;
                }
                continue;
            }
            if (v.ampSmoothedQ23 <= 8)
            {
                const Q23 diff = v.ampTargetQ23 - v.ampSmoothedQ23;
                Q23 nextAmp = v.ampSmoothedQ23;
                if (diff != 0)
                {
                    Q23 step = mulSplit15 (diff, v.ampAlpha.hi, v.ampAlpha.lo);
                    if (step == 0)
                        step = diff > 0 ? 1 : -1;
                    nextAmp = sat24 (v.ampSmoothedQ23 + step);
                }
                if (nextAmp == v.ampSmoothedQ23)
                {
                    v.ampMoving = false;
                }
                else
                {
                    v.ampSmoothedQ23 = nextAmp;
                    v.ampSplit = splitCoeff15 (nextAmp);
                }
                v.active = v.held = v.sustained = false;
                continue;
            }
            // Env is idle and ampSmoothedQ23 > 8 and ampMoving: count exact active samples before <= 8.
            anyActiveInChunk = true;
            Q23 cur = v.ampSmoothedQ23;
            const Q23 tgt = v.ampTargetQ23;
            const std::int32_t aHi = v.ampAlpha.hi, aLo = v.ampAlpha.lo;
            int len = 0;
            bool stoppedEarly = false;
            while (len < n)
            {
                const Q23 diff = tgt - cur;
                if (diff == 0)
                {
                    len = n;
                    break;
                }
                Q23 step = mulSplit15 (diff, aHi, aLo);
                if (step == 0)
                    step = diff > 0 ? 1 : -1;
                const Q23 nextAmp = sat24 (cur + step);
                if (nextAmp == cur)
                {
                    len = n;
                    break;
                }
                cur = nextAmp;
                if (cur <= 8)
                {
                    stoppedEarly = true;
                    break;
                }
                ++len;
            }
            tailIdx[tailCount] = i;
            tailLen[tailCount] = stoppedEarly ? len : n;
            ++tailCount;
        }

        int oscPos = 0;
        while (oscPos + 4 <= fullCount)
        {
            OscillatorPair* const ops[4] {
                &voices_[static_cast<std::size_t> (fullIdx[oscPos])].oscillators,
                &voices_[static_cast<std::size_t> (fullIdx[oscPos + 1])].oscillators,
                &voices_[static_cast<std::size_t> (fullIdx[oscPos + 2])].oscillators,
                &voices_[static_cast<std::size_t> (fullIdx[oscPos + 3])].oscillators
            };
            if (OscillatorPair::canProcess4SuperSaw (ops))
            {
                Q23* const bufs[4] { voiceBuf[oscPos], voiceBuf[oscPos + 1], voiceBuf[oscPos + 2], voiceBuf[oscPos + 3] };
                OscillatorPair::process4SuperSawBlockQ23 (ops, bufs, n);
                oscPos += 4;
                continue;
            }
            ops[0]->processBlockQ23 (voiceBuf[oscPos], n, random_);
            ++oscPos;
        }
        while (oscPos < fullCount)
        {
            voices_[static_cast<std::size_t> (fullIdx[oscPos])].oscillators.processBlockQ23 (voiceBuf[oscPos], n, random_);
            ++oscPos;
        }

        int fltPos = 0;
        while (fltPos + 4 <= fullCount)
        {
            Voice* const v0 = &voices_[static_cast<std::size_t> (fullIdx[fltPos])];
            Voice* const v1 = &voices_[static_cast<std::size_t> (fullIdx[fltPos + 1])];
            Voice* const v2 = &voices_[static_cast<std::size_t> (fullIdx[fltPos + 2])];
            Voice* const v3 = &voices_[static_cast<std::size_t> (fullIdx[fltPos + 3])];
            const FilterType t = v0->patch.filter.type;
            const bool steep = v0->patch.filter.steep;
            if (v0->filter.isFastBatchSafe()
                && v1->filter.isFastBatchSafe() && v1->patch.filter.type == t && v1->patch.filter.steep == steep
                && v2->filter.isFastBatchSafe() && v2->patch.filter.type == t && v2->patch.filter.steep == steep
                && v3->filter.isFastBatchSafe() && v3->patch.filter.type == t && v3->patch.filter.steep == steep)
            {
                Filter* const fs[4] { &v0->filter, &v1->filter, &v2->filter, &v3->filter };
                Q23* const bufs[4] { voiceBuf[fltPos], voiceBuf[fltPos + 1], voiceBuf[fltPos + 2], voiceBuf[fltPos + 3] };
                Filter::process4BlockQ23 (fs, bufs, n, t, steep);
                fltPos += 4;
                continue;
            }
            v0->filter.processBlockQ23 (voiceBuf[fltPos], n);
            ++fltPos;
        }
        while (fltPos < fullCount)
        {
            voices_[static_cast<std::size_t> (fullIdx[fltPos])].filter.processBlockQ23 (voiceBuf[fltPos], n);
            ++fltPos;
        }

        const Q23 spreadStart = s.spreadQ23;
        const Q23 spreadTarget = s.spreadTargetQ23;
        const bool useStereo = spreadStart != 0 || spreadTarget != 0;
        Q23 fxL[kChunkSize], fxR[kChunkSize];
        if (! useStereo)
        {
            s.stereoActive = false;
            std::int32_t voiceSum[kChunkSize] {};
            for (int k = 0; k < fullCount; ++k)
            {
                Voice& v = voices_[static_cast<std::size_t> (fullIdx[k])];
                mixVoiceAmp (v.ampSmoothedQ23, v.ampTargetQ23, v.ampAlpha, v.ampSplit, v.ampMoving,
                             v.active, v.held, v.sustained, voiceBuf[k], n, n,
                             [&voiceSum] (int j, Q23 val) noexcept { voiceSum[j] += val; });
            }
            for (int t = 0; t < tailCount; ++t)
            {
                Voice& v = voices_[static_cast<std::size_t> (tailIdx[t])];
                const int activeLen = tailLen[t];
                Q23 tBuf[kChunkSize];
                if (activeLen > 0)
                {
                    v.oscillators.processBlockQ23 (tBuf, activeLen, random_);
                    v.filter.processBlockQ23 (tBuf, activeLen);
                }
                mixVoiceAmp (v.ampSmoothedQ23, v.ampTargetQ23, v.ampAlpha, v.ampSplit, v.ampMoving,
                             v.active, v.held, v.sustained, tBuf, activeLen, n,
                             [&voiceSum] (int j, Q23 val) noexcept { voiceSum[j] += val; });
            }
            Q23 toned[kChunkSize];
            for (int j = 0; j < n; ++j)
                toned[j] = sat24 (voiceSum[j] * 2);
            s.tone.processBlockSaturatingQ23 (toned, n);
            s.delay.processBlockMixQ23 (toned, fxL, fxR, n);
            s.chorus.processBlockMixQ23 (fxL, fxR, n);
        }
        else
        {
            if (! s.stereoActive)
            {
                s.toneR.copyStateFrom (s.tone);
                s.stereoActive = true;
            }
            Q23 spreadEnd = spreadStart;
            if (spreadStart != spreadTarget)
            {
                Q23 curSpread = spreadStart;
                for (int j = 0; j < n; ++j)
                    curSpread = smoothStepQ23 (curSpread, spreadTarget, 8);
                spreadEnd = curSpread;
                s.spreadQ23 = curSpread;
            }
            const bool spreadMoving = spreadStart != spreadEnd;
            const double spreadNormStart = fromQ23 (spreadStart);
            const double spreadNormEnd = fromQ23 (spreadEnd);
            std::int32_t voiceSumL[kChunkSize] {}, voiceSumR[kChunkSize] {};

            auto sumStereoVoice = [&] (Voice& v, const Q23* buf, int activeLen) noexcept
            {
                if (! spreadMoving)
                {
                    const Stereo g = unisonStereoHalfGains (spreadNormStart, v.unisonPan);
                    const Coeff15 spL = splitCoeff15 (toQ23 (g.l));
                    const Coeff15 spR = splitCoeff15 (toQ23 (g.r));
                    mixVoiceAmp (v.ampSmoothedQ23, v.ampTargetQ23, v.ampAlpha, v.ampSplit, v.ampMoving,
                                 v.active, v.held, v.sustained, buf, activeLen, n,
                                 [&voiceSumL, &voiceSumR, spL, spR] (int j, Q23 val) noexcept
                                 {
                                     voiceSumL[j] += mulSplit15 (val, spL.hi, spL.lo) * 2;
                                     voiceSumR[j] += mulSplit15 (val, spR.hi, spR.lo) * 2;
                                 });
                }
                else
                {
                    const Stereo g0 = unisonStereoHalfGains (spreadNormStart, v.unisonPan);
                    const Stereo g1 = unisonStereoHalfGains (spreadNormEnd, v.unisonPan);
                    const Q23 gL0Q = toQ23 (g0.l), gL1Q = toQ23 (g1.l);
                    const Q23 gR0Q = toQ23 (g0.r), gR1Q = toQ23 (g1.r);
                    const std::int64_t stepLQ = gL1Q - gL0Q;
                    const std::int64_t stepRQ = gR1Q - gR0Q;
                    mixVoiceAmp (v.ampSmoothedQ23, v.ampTargetQ23, v.ampAlpha, v.ampSplit, v.ampMoving,
                                 v.active, v.held, v.sustained, buf, activeLen, n,
                                 [&voiceSumL, &voiceSumR, gL0Q, gR0Q, stepLQ, stepRQ, n] (int j, Q23 val) noexcept
                                 {
                                     const Q23 curLQ = static_cast<Q23> (gL0Q + (stepLQ * j) / n);
                                     const Q23 curRQ = static_cast<Q23> (gR0Q + (stepRQ * j) / n);
                                     voiceSumL[j] += mulCoeff15 (val, curLQ) * 2;
                                     voiceSumR[j] += mulCoeff15 (val, curRQ) * 2;
                                 });
                }
            };

            for (int k = 0; k < fullCount; ++k)
                sumStereoVoice (voices_[static_cast<std::size_t> (fullIdx[k])], voiceBuf[k], n);
            for (int t = 0; t < tailCount; ++t)
            {
                Voice& v = voices_[static_cast<std::size_t> (tailIdx[t])];
                const int activeLen = tailLen[t];
                Q23 tBuf[kChunkSize];
                if (activeLen > 0)
                {
                    v.oscillators.processBlockQ23 (tBuf, activeLen, random_);
                    v.filter.processBlockQ23 (tBuf, activeLen);
                }
                sumStereoVoice (v, tBuf, activeLen);
            }

            Q23 tonedL[kChunkSize], tonedR[kChunkSize];
            for (int j = 0; j < n; ++j)
            {
                tonedL[j] = sat24 (voiceSumL[j] * 2);
                tonedR[j] = sat24 (voiceSumR[j] * 2);
            }
            s.tone.processBlockSaturatingQ23 (tonedL, n);
            s.toneR.processBlockSaturatingQ23 (tonedR, n);
            s.delay.processBlockMixStereoQ23 (tonedL, tonedR, fxL, fxR, n);
            s.chorus.processBlockMixQ23 (fxL, fxR, n);
        }

        const int gainShift = std::clamp (s.patch.patchGain, 0, 2);
        const std::int64_t gainScale = std::int64_t { 1 } << gainShift;
        const Q23 gainTarget = PartState::kGainUnitQ20 << gainShift;
        std::int32_t* const dL = partL[part];
        std::int32_t* const dR = partR[part];
        if (s.panLQ23 == s.panTargetLQ23 && s.panRQ23 == s.panTargetRQ23 && s.patchGainQ20 == gainTarget)
        {
            const std::int32_t lHi = s.panLSplit.hi, lLo = s.panLSplit.lo;
            const std::int32_t rHi = s.panRSplit.hi, rLo = s.panRSplit.lo;
            if (gainScale == 1)
            {
                for (int j = 0; j < n; ++j)
                {
                    dL[j] = mulSplit15 (fxL[j], lHi, lLo);
                    dR[j] = mulSplit15 (fxR[j], rHi, rLo);
                }
            }
            else
            {
                for (int j = 0; j < n; ++j)
                {
                    dL[j] = sat24 (static_cast<std::int64_t> (mulSplit15 (fxL[j], lHi, lLo)) * gainScale);
                    dR[j] = sat24 (static_cast<std::int64_t> (mulSplit15 (fxR[j], rHi, rLo)) * gainScale);
                }
            }
        }
        else
        {
            Q23 pL = s.panLQ23, pR = s.panRQ23, g = s.patchGainQ20;
            const Q23 tL = s.panTargetLQ23, tR = s.panTargetRQ23;
            Coeff15 lSp = s.panLSplit, rSp = s.panRSplit;
            for (int j = 0; j < n; ++j)
            {
                if (pL != tL)
                {
                    pL = smoothStepQ23 (pL, tL, 9);
                    lSp = splitCoeff15 (pL);
                }
                if (pR != tR)
                {
                    pR = smoothStepQ23 (pR, tR, 9);
                    rSp = splitCoeff15 (pR);
                }
                if (g != gainTarget)
                    g = smoothStepQ23 (g, gainTarget, 8);
                const std::int32_t wl = mulSplit15 (fxL[j], lSp.hi, lSp.lo);
                const std::int32_t wr = mulSplit15 (fxR[j], rSp.hi, rSp.lo);
                if (g == PartState::kGainUnitQ20)
                {
                    dL[j] = wl;
                    dR[j] = wr;
                }
                else
                {
                    const std::int64_t pL64 = static_cast<std::int64_t> (wl) * g;
                    const std::int64_t pR64 = static_cast<std::int64_t> (wr) * g;
                    dL[j] = sat24 (pL64 >= 0 ? (pL64 >> 20) : -((-pL64) >> 20));
                    dR[j] = sat24 (pR64 >= 0 ? (pR64 >> 20) : -((-pR64) >> 20));
                }
            }
            s.panLQ23 = pL; s.panRQ23 = pR;
            s.panLSplit = lSp; s.panRSplit = rSp;
            s.patchGainQ20 = g;
        }
    }

    const auto encodeDacWords = [n] (const std::int32_t* srcL, const std::int32_t* srcR, StereoQ23* dst) noexcept
    {
        for (int j = 0; j < n; ++j)
        {
            const Q23 sumL = sat24 (srcL[j] * 2) >> 2;
            const Q23 sumR = sat24 (srcR[j] * 2) >> 2;
            dst[j] = { sat24 (static_cast<std::int64_t> (sumL) * 12),
                       sat24 (static_cast<std::int64_t> (sumR) * 12) };
        }
    };

    StereoQ23 dacWords[kChunkSize];
    if (mode_ == KeyMode::Single)
    {
        const int sp = static_cast<int> (singlePart_);
        encodeDacWords (partL[sp], partR[sp], dacWords);
    }
    else
    {
        std::int32_t pannedL[kChunkSize], pannedR[kChunkSize];
        for (int j = 0; j < n; ++j)
        {
            pannedL[j] = partL[0][j] + partL[1][j];
            pannedR[j] = partR[0][j] + partR[1][j];
        }
        encodeDacWords (pannedL, pannedR, dacWords);
    }
    output_.processBlockQ23 (dacWords, out, n);

    if (partAOut != nullptr)
    {
        StereoQ23 partWords[kChunkSize];
        encodeDacWords (partL[0], partR[0], partWords);
        partOutput_[0].processBlockQ23 (partWords, partAOut, n);
    }
    if (partBOut != nullptr)
    {
        StereoQ23 partWords[kChunkSize];
        encodeDacWords (partL[1], partR[1], partWords);
        partOutput_[1].processBlockQ23 (partWords, partBOut, n);
    }

    if (modeFadeState_ == ModeFadeState::FadeOut)
    {
        for (int j = 0; j < n; ++j)
        {
            modeFade_ = std::max (0, modeFade_ - 1);
            const double g = static_cast<double> (modeFade_) / 128.0;
            out[j].l *= g;
            out[j].r *= g;
            if (partAOut != nullptr) { partAOut[j].l *= g; partAOut[j].r *= g; }
            if (partBOut != nullptr) { partBOut[j].l *= g; partBOut[j].r *= g; }
        }
    }
    else if (modeFadeState_ == ModeFadeState::FadeIn)
    {
        for (int j = 0; j < n; ++j)
        {
            modeFade_ = std::min (128, modeFade_ + 1);
            const double g = static_cast<double> (modeFade_) / 128.0;
            out[j].l *= g;
            out[j].r *= g;
            if (partAOut != nullptr) { partAOut[j].l *= g; partAOut[j].r *= g; }
            if (partBOut != nullptr) { partBOut[j].l *= g; partBOut[j].r *= g; }
        }
        if (modeFade_ >= 128)
            modeFadeState_ = ModeFadeState::Idle;
    }

    if (anyActiveInChunk)
    {
        silentTicks_ = 0;
    }
    else
    {
        // With DAC Off there are no coupling caps to drain ToneControl's ~-102 dBFS fixed-point DC floor.
        const double silenceCeiling = output_.dacEnabled() ? 1.0e-8 : 2.5e-5;
        int sCount = silentTicks_;
        for (int j = 0; j < n; ++j)
            sCount = (protocodus::dsp::math::Abs (out[j].l) <= silenceCeiling && protocodus::dsp::math::Abs (out[j].r) <= silenceCeiling) ? (sCount + 1) : 0;
        silentTicks_ = sCount;
    }
}

void Engine::renderTicks (Stereo* out, int count, Stereo* partAOut, Stereo* partBOut) noexcept
{
    auto dispatchArp = [this] (const Arpeggiator::Event& ev) noexcept
    {
        if (ev.onNote >= 0)
            arpPlayingVel_ = ev.onVel;
        if (ev.onNote >= 0 && ev.offNote >= 0 && ev.onNote != ev.offNote)
        {
            voiceNoteOn (ev.onNote, ev.onVel, arpMaskForNote (ev.onNote));
            voiceNoteOff (ev.offNote, false);
        }
        else
        {
            if (ev.offNote >= 0)
                voiceNoteOff (ev.offNote, false);
            if (ev.onNote >= 0)
                voiceNoteOn (ev.onNote, ev.onVel, arpMaskForNote (ev.onNote));
        }
    };

    int pos = 0;
    while (pos < count)
    {
        while (arp_.active() && arp_.ticksUntilEvent() == 0)
        {
            const auto ev = arp_.advance (0);
            dispatchArp (ev);
            if (ev.offNote < 0 && ev.onNote < 0)
                break;
        }
        if (untilControl_ <= 1)
        {
            untilControl_ = kEnvelopeInterval + 1;
            control();
        }
        const int minEnvTick = untilControl_ - 1;
        const int fadeStep = (modeFadeState_ == ModeFadeState::FadeOut) ? std::max (1, modeFade_) : kChunkSize;
        const int arpStep = arp_.active() ? std::max (1, arp_.ticksUntilEvent()) : kChunkSize;
        const int n = std::min ({ count - pos, minEnvTick, arpStep, fadeStep, kChunkSize });
        untilControl_ -= n;
        renderChunk (out + pos, n, partAOut != nullptr ? partAOut + pos : nullptr,
                     partBOut != nullptr ? partBOut + pos : nullptr);
        pos += n;
        if (modeFadeState_ == ModeFadeState::FadeOut && modeFade_ <= 0)
        {
            mode_ = pendingMode_;
            singlePart_ = pendingSinglePart_;
            voiceAssign_ = pendingVoiceAssign_;
            for (Voice& v : voices_)
            {
                v.active = v.held = v.sustained = false;
                v.ampEnv.reset();
                v.filterEnv.reset();
                v.pitchEnv.reset();
                v.filter.reset();
                v.ampBaseQ22 = v.ampTargetQ23 = v.ampSmoothedQ23 = 0;
                v.ampSplit = {};
                v.ampMoving = false;
            }
            for (PartState& s : parts_)
            {
                s.keyCount = 0;
                s.hasPlayed = false;
            }
            for (int part = firstPart(); part < endPart(); ++part)
                applyUnisonVoiceParams (part);
            if (arp_.active() && arp_.playingNote() >= 0)
            {
                const int note = arp_.playingNote();
                voiceNoteOn (note, arpPlayingVel_, arpMaskForNote (note));
            }
            modeFadeState_ = ModeFadeState::FadeIn;
        }
        if (contModMoving_)
            stepContinuousMod (n);
        if (arp_.active())
            dispatchArp (arp_.advance (n));
    }
}

void Engine::advanceIdleTicks (int ticks) noexcept
{
    if (ticks <= 0)
        return;
    for (int part = firstPart(); part < endPart(); ++part)
        parts_[static_cast<std::size_t> (part)].chorus.advanceIdlePhase (ticks);

    int rem = ticks;
    while (rem > 0)
    {
        if (untilControl_ <= 1)
        {
            untilControl_ = kEnvelopeInterval + 1;
            control();
        }
        const int step = std::min (rem, untilControl_ - 1);
        untilControl_ -= step;
        rem -= step;
    }
}

Stereo Engine::tick() noexcept
{
    Stereo out {};
    renderTicks (&out, 1);
    return out;
}

void Engine::render (float* left, float* right, int frames) noexcept
{
    render (left, right, frames, nullptr, nullptr, nullptr, nullptr);
}

void Engine::render (float* left, float* right, int frames,
                     float* partALeft, float* partARight,
                     float* partBLeft, float* partBRight) noexcept
{
    if (frames <= 0 || left == nullptr || right == nullptr)
        return;
    const bool needA = dualCapable_ && partALeft != nullptr && partARight != nullptr;
    const bool needB = dualCapable_ && partBLeft != nullptr && partBRight != nullptr;
    if (needA && ! partOutConnected_[0])
        partResampler_[0].resetHistoryOnly();
    if (needB && ! partOutConnected_[1])
        partResampler_[1].resetHistoryOnly();
    partOutConnected_[0] = needA;
    partOutConnected_[1] = needB;

    bool anyActive = false;
    for (const Voice& v : voices_)
        if (v.active) { anyActive = true; break; }

    int idleThreshold = kIdleTicksThreshold;
    for (int part = firstPart(); part < endPart(); ++part)
        idleThreshold = std::max (idleThreshold, parts_[static_cast<std::size_t> (part)].delay.maxDelayTicks() + 8192 + 4096);

    if (! arp_.active() && modeFadeState_ == ModeFadeState::Idle
        && (! everTriggered_ || (! anyActive && silentTicks_ >= idleThreshold)))
    {
        if (! wasIdle_)
        {
            wasIdle_ = true;
            resampler_.resetHistoryOnly();
            if (dualCapable_)
            {
                partResampler_[0].resetHistoryOnly();
                partResampler_[1].resetHistoryOnly();
            }
            for (PartState& s : parts_)
            {
                s.panLQ23 = s.panTargetLQ23;
                s.panRQ23 = s.panTargetRQ23;
                s.panLSplit = splitCoeff15 (s.panLQ23);
                s.panRSplit = splitCoeff15 (s.panRQ23);
                s.patchGainQ20 = PartState::kGainUnitQ20 << std::clamp (s.patch.patchGain, 0, 2);
            }
            volCur_ = volume_;
        }
        std::fill_n (left, frames, 0.0f);
        std::fill_n (right, frames, 0.0f);
        if (needA)
        {
            std::fill_n (partALeft, frames, 0.0f);
            std::fill_n (partARight, frames, 0.0f);
        }
        if (needB)
        {
            std::fill_n (partBLeft, frames, 0.0f);
            std::fill_n (partBRight, frames, 0.0f);
        }
        const int ticks = resampler_.advanceIdle (frames);
        if (dualCapable_)
        {
            partResampler_[0].advanceIdle (frames);
            partResampler_[1].advanceIdle (frames);
        }
        advanceIdleTicks (ticks);
        return;
    }
    wasIdle_ = false;

    const double volTarget = volume_;
    bool volSteady = (volCur_ == volTarget);

    if (resampler_.isPassthrough())
    {
        Stereo out[kChunkSize], outA[kChunkSize], outB[kChunkSize];
        int pos = 0;
        while (pos < frames)
        {
            const int n = std::min (frames - pos, kChunkSize);
            renderTicks (out, n, needA ? outA : nullptr, needB ? outB : nullptr);
            if (volSteady)
            {
                for (int i = 0; i < n; ++i)
                {
                    left[pos + i] = static_cast<float> (volTarget * out[i].l);
                    right[pos + i] = static_cast<float> (volTarget * out[i].r);
                    if (needA)
                    {
                        partALeft[pos + i] = static_cast<float> (volTarget * outA[i].l);
                        partARight[pos + i] = static_cast<float> (volTarget * outA[i].r);
                    }
                    if (needB)
                    {
                        partBLeft[pos + i] = static_cast<float> (volTarget * outB[i].l);
                        partBRight[pos + i] = static_cast<float> (volTarget * outB[i].r);
                    }
                }
            }
            else
            {
                for (int i = 0; i < n; ++i)
                {
                    volCur_ = protocodus::dsp::control::SettlingGlide (volCur_, volTarget, volAlpha_, 1.0e-7);
                    left[pos + i] = static_cast<float> (volCur_ * out[i].l);
                    right[pos + i] = static_cast<float> (volCur_ * out[i].r);
                    if (needA)
                    {
                        partALeft[pos + i] = static_cast<float> (volCur_ * outA[i].l);
                        partARight[pos + i] = static_cast<float> (volCur_ * outA[i].r);
                    }
                    if (needB)
                    {
                        partBLeft[pos + i] = static_cast<float> (volCur_ * outB[i].l);
                        partBRight[pos + i] = static_cast<float> (volCur_ * outB[i].r);
                    }
                }
                volSteady = (volCur_ == volTarget);
            }
            pos += n;
        }
        return;
    }

    constexpr int maxTickBuf = 128;
    const int hostBatch = std::max (1, std::min (64, static_cast<int> (96.0 * hostRate_ / kEngineRate)));
    Stereo tickBuf[maxTickBuf], tickBufA[maxTickBuf], tickBufB[maxTickBuf];
    int pos = 0;
    while (pos < frames)
    {
        const int sub = std::min (frames - pos, hostBatch);
        const int needed = resampler_.ticksNeededForFrames (sub);
        if (needed <= maxTickBuf)
        {
            renderTicks (tickBuf, needed, needA ? tickBufA : nullptr, needB ? tickBufB : nullptr);
            if (volSteady)
            {
                resampler_.processBlockFromTicks (tickBuf, left + pos, right + pos, sub, volTarget);
                if (needA)
                    partResampler_[0].processBlockFromTicks (tickBufA, partALeft + pos, partARight + pos, sub, volTarget);
                else if (dualCapable_)
                    partResampler_[0].advanceIdle (sub);
                if (needB)
                    partResampler_[1].processBlockFromTicks (tickBufB, partBLeft + pos, partBRight + pos, sub, volTarget);
                else if (dualCapable_)
                    partResampler_[1].advanceIdle (sub);
            }
            else
            {
                resampler_.processBlockFromTicks (tickBuf, left + pos, right + pos, sub, 1.0);
                if (needA)
                    partResampler_[0].processBlockFromTicks (tickBufA, partALeft + pos, partARight + pos, sub, 1.0);
                else if (dualCapable_)
                    partResampler_[0].advanceIdle (sub);
                if (needB)
                    partResampler_[1].processBlockFromTicks (tickBufB, partBLeft + pos, partBRight + pos, sub, 1.0);
                else if (dualCapable_)
                    partResampler_[1].advanceIdle (sub);
                for (int i = 0; i < sub; ++i)
                {
                    volCur_ = protocodus::dsp::control::SettlingGlide (volCur_, volTarget, volAlpha_, 1.0e-7);
                    left[pos + i] = static_cast<float> (volCur_ * left[pos + i]);
                    right[pos + i] = static_cast<float> (volCur_ * right[pos + i]);
                    if (needA)
                    {
                        partALeft[pos + i] = static_cast<float> (volCur_ * partALeft[pos + i]);
                        partARight[pos + i] = static_cast<float> (volCur_ * partARight[pos + i]);
                    }
                    if (needB)
                    {
                        partBLeft[pos + i] = static_cast<float> (volCur_ * partBLeft[pos + i]);
                        partBRight[pos + i] = static_cast<float> (volCur_ * partBRight[pos + i]);
                    }
                }
                volSteady = (volCur_ == volTarget);
            }
        }
        else
        {
            for (int i = 0; i < sub; ++i)
            {
                const Stereo out = resampler_.process ([this] { return tick(); });
                if (! volSteady)
                    volCur_ = protocodus::dsp::control::SettlingGlide (volCur_, volTarget, volAlpha_, 1.0e-7);
                const double g = volSteady ? volTarget : volCur_;
                left[pos + i] = static_cast<float> (g * out.l);
                right[pos + i] = static_cast<float> (g * out.r);
            }
            if (dualCapable_)
            {
                partResampler_[0].advanceIdle (sub);
                partResampler_[1].advanceIdle (sub);
                if (needA)
                {
                    std::fill_n (partALeft + pos, sub, 0.0f);
                    std::fill_n (partARight + pos, sub, 0.0f);
                }
                if (needB)
                {
                    std::fill_n (partBLeft + pos, sub, 0.0f);
                    std::fill_n (partBRight + pos, sub, 0.0f);
                }
            }
            volSteady = (volCur_ == volTarget);
        }
        pos += sub;
    }
}
} // namespace trancera
