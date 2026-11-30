// Two-stage state-variable voice filter with per-stage rail saturation.
#pragma once

#include "Core.h"
#include "TranceraPatch.h"
#include "Mapping.h"

#include <array>

namespace trancera
{
class Filter
{
public:
    void reset() noexcept
    {
        low_ = { 0, 0 };
        band_ = { 0, 0 };
        stage1Prev_ = 0;
        oldLow1_ = oldBand1_ = oldStage1Prev_ = 0;
        modeFade_ = 0;
        fMoving_ = qMoving_ = compMoving_ = false;
        fresh_ = true;
        lowD_ = { 0.0, 0.0 };
        bandD_ = { 0.0, 0.0 };
        stage1PrevD_ = 0.0;
        freshD_ = true;
    }

    void configure (double coefficient, double resonance, FilterType type, bool steep,
                    double fSmoothAlpha = 1.0 / 512.0, double qSmoothAlpha = 1.0 / 512.0) noexcept
    {
        const double fClamped = std::clamp (coefficient, 1.0 / 1024.0, 1.0);
        const double qHalf = mapping::resonanceQHalf (resonance, fClamped);
        const double comp = steep ? 1.0 : mapping::resonance12AmpComp (resonance);
        fTargetD_ = fClamped;
        qHalfTargetD_ = qHalf;
        comp12D_ = comp;
        fSmoothD_ = std::clamp (fSmoothAlpha, 0.0, 1.0);
        qSmoothD_ = std::clamp (qSmoothAlpha, 0.0, 1.0);
        if (freshD_)
        {
            fD_ = fTargetD_;
            qHalfD_ = qHalfTargetD_;
            freshD_ = false;
        }
        configureQ23 (toQ23 (fClamped), toQ23 (qHalf), toQ23 (comp), type, steep,
                      toQ23 (fSmoothAlpha), toQ23 (qSmoothAlpha));
    }

    void configureQ23 (Q23 fTarget, Q23 qHalfTarget, Q23 comp12, FilterType type, bool steep,
                       Q23 fSmoothAlpha = 1 << 14, Q23 qSmoothAlpha = 1 << 14) noexcept
    {
        fAlphaQ15_ = std::max<std::int32_t> (1, std::clamp (fSmoothAlpha, 1, kQ23Max) >> 8);
        qAlphaQ15_ = std::max<std::int32_t> (1, std::clamp (qSmoothAlpha, 1, kQ23Max) >> 8);
        fTarget_ = std::clamp (fTarget, 8192, kQ23Max);
        qHalfTarget_ = std::clamp (qHalfTarget, 0, kQ23One >> 1);
        comp12Target_ = std::clamp (comp12, 0, kQ23One);
        if (fresh_)
        {
            type_ = prevType_ = type;
            steep_ = prevSteep_ = steep;
            f_ = fTarget_;
            qHalf_ = qHalfTarget_;
            comp12_ = comp12Target_;
            fQ15_ = f_ >> 8;
            qQ15_ = qHalf_ >> 8;
            comp12Q15_ = comp12_ >> 8;
            oldLow1_ = oldBand1_ = oldStage1Prev_ = 0;
            modeFade_ = 0;
            fMoving_ = qMoving_ = compMoving_ = false;
            fresh_ = false;
        }
        else
        {
            if (type != type_ || steep != steep_)
            {
                if (modeFade_ > 0 && type == prevType_ && steep == prevSteep_)
                {
                    std::swap (low_[1], oldLow1_);
                    std::swap (band_[1], oldBand1_);
                    std::swap (stage1Prev_, oldStage1Prev_);
                    prevType_ = type_;
                    prevSteep_ = steep_;
                    type_ = type;
                    steep_ = steep;
                    modeFade_ = 256 - modeFade_;
                }
                else
                {
                    prevType_ = type_;
                    prevSteep_ = steep_;
                    oldLow1_ = low_[1];
                    oldBand1_ = band_[1];
                    oldStage1Prev_ = stage1Prev_;
                    low_[1] = band_[1] = stage1Prev_ = 0;
                    type_ = type;
                    steep_ = steep;
                    modeFade_ = 256;
                }
            }
            fMoving_ = f_ != fTarget_;
            qMoving_ = qHalf_ != qHalfTarget_;
            compMoving_ = comp12_ != comp12Target_;
        }
    }

    bool isFastBatchSafe() const noexcept { return modeFade_ == 0; }

    Q23 processQ23 (Q23 x) noexcept
    {
        if (fMoving_)
        {
            f_ = stepTowardsQ15 (f_, fTarget_, fAlphaQ15_, 8192, kQ23Max);
            fQ15_ = f_ >> 8;
            fMoving_ = f_ != fTarget_;
        }
        if (qMoving_)
        {
            qHalf_ = stepTowardsQ15 (qHalf_, qHalfTarget_, qAlphaQ15_, 0, kQ23One >> 1);
            qQ15_ = qHalf_ >> 8;
            qMoving_ = qHalf_ != qHalfTarget_;
        }
        if (compMoving_)
        {
            comp12_ = stepTowardsQ15 (comp12_, comp12Target_, qAlphaQ15_, 0, kQ23One);
            comp12Q15_ = comp12_ >> 8;
            compMoving_ = comp12_ != comp12Target_;
        }

        low_[0] = sat24 (low_[0] + mulQ15 (band_[0], fQ15_));
        const Q23 h0 = sat24 (x - sat24 (low_[0] + mulQ15x2 (band_[0], qQ15_)));
        band_[0] = sat24 (band_[0] + mulQ15 (h0, fQ15_));

        if (modeFade_ > 0)
        {
            auto pick1 = [&] (FilterType ft) noexcept -> Q23
            {
                return ft == FilterType::LowPass ? low_[0] : (ft == FilterType::BandPass ? band_[0] : h0);
            };
            auto stepStage2 = [&] (Q23 in1, Q23& l1, Q23& b1, Q23& prev1, FilterType ft) noexcept -> Q23
            {
                const Q23 s2In = prev1;
                prev1 = in1;
                l1 = sat24 (l1 + mulQ15 (b1, fQ15_));
                const Q23 h1 = sat24 (mulQ15x2 (s2In, qQ15_) - sat24 (l1 + mulQ15x2 (b1, qQ15_)));
                b1 = sat24 (b1 + mulQ15 (h1, fQ15_));
                return ft == FilterType::LowPass ? l1 : (ft == FilterType::BandPass ? b1 : h1);
            };
            const Q23 yOld1 = pick1 (prevType_);
            const Q23 yNew1 = pick1 (type_);
            const Q23 oldOut = prevSteep_ ? stepStage2 (yOld1, oldLow1_, oldBand1_, oldStage1Prev_, prevType_)
                                          : sat24 (mulQ15 (yOld1, comp12Q15_));
            const Q23 newOut = steep_ ? stepStage2 (yNew1, low_[1], band_[1], stage1Prev_, type_)
                                      : sat24 (mulQ15 (yNew1, comp12Q15_));
            const Q23 out = static_cast<Q23> ((static_cast<std::int64_t> (oldOut) * modeFade_
                                               + static_cast<std::int64_t> (newOut) * (256 - modeFade_)) >> 8);
            --modeFade_;
            return out;
        }

        const Q23 y = type_ == FilterType::LowPass ? low_[0]
                    : type_ == FilterType::BandPass ? band_[0] : h0;
        if (! steep_)
            return sat24 (mulQ15 (y, comp12Q15_));

        // Second stage consumes Stage 1's latched output from the preceding sample.
        const Q23 stage2In = stage1Prev_;
        stage1Prev_ = y;
        low_[1] = sat24 (low_[1] + mulQ15 (band_[1], fQ15_));
        const Q23 h1 = sat24 (mulQ15x2 (stage2In, qQ15_) - sat24 (low_[1] + mulQ15x2 (band_[1], qQ15_)));
        band_[1] = sat24 (band_[1] + mulQ15 (h1, fQ15_));
        return type_ == FilterType::LowPass ? low_[1]
             : type_ == FilterType::BandPass ? band_[1] : h1;
    }

    void processBlockQ23 (Q23* buf, int n) noexcept
    {
        int i = 0;
        while (i < n && (modeFade_ > 0 || compMoving_))
        {
            buf[i] = processQ23 (buf[i]);
            ++i;
        }
        if (i >= n)
            return;
        if (! steep_)
        {
            switch (type_)
            {
                case FilterType::LowPass:  runBlockImpl<false, FilterType::LowPass> (buf + i, n - i); break;
                case FilterType::BandPass: runBlockImpl<false, FilterType::BandPass> (buf + i, n - i); break;
                case FilterType::HighPass: runBlockImpl<false, FilterType::HighPass> (buf + i, n - i); break;
            }
            return;
        }
        switch (type_)
        {
            case FilterType::LowPass:  runBlockImpl<true, FilterType::LowPass> (buf + i, n - i); break;
            case FilterType::BandPass: runBlockImpl<true, FilterType::BandPass> (buf + i, n - i); break;
            case FilterType::HighPass: runBlockImpl<true, FilterType::HighPass> (buf + i, n - i); break;
        }
    }

    static void process4BlockQ23 (Filter* const f[4], Q23* const bufs[4], int n, FilterType type, bool steep) noexcept
    {
        if (! f[0]->isFastBatchSafe() || ! f[1]->isFastBatchSafe()
            || ! f[2]->isFastBatchSafe() || ! f[3]->isFastBatchSafe())
        {
            for (int k = 0; k < 4; ++k)
                f[k]->processBlockQ23 (bufs[k], n);
            return;
        }
        if (! steep)
        {
            switch (type)
            {
                case FilterType::LowPass:  run4BlockImpl<false, FilterType::LowPass> (f, bufs, n); break;
                case FilterType::BandPass: run4BlockImpl<false, FilterType::BandPass> (f, bufs, n); break;
                case FilterType::HighPass: run4BlockImpl<false, FilterType::HighPass> (f, bufs, n); break;
            }
            return;
        }
        switch (type)
        {
            case FilterType::LowPass:  run4BlockImpl<true, FilterType::LowPass> (f, bufs, n); break;
            case FilterType::BandPass: run4BlockImpl<true, FilterType::BandPass> (f, bufs, n); break;
            case FilterType::HighPass: run4BlockImpl<true, FilterType::HighPass> (f, bufs, n); break;
        }
    }

    double process (double x) noexcept
    {
        fD_ += fSmoothD_ * (fTargetD_ - fD_);
        qHalfD_ += qSmoothD_ * (qHalfTargetD_ - qHalfD_);

        lowD_[0] = sat (lowD_[0] + fD_ * bandD_[0]);
        const double h0 = sat (x - sat (lowD_[0] + 2.0 * qHalfD_ * bandD_[0]));
        bandD_[0] = sat (bandD_[0] + fD_ * h0);
        const double y = type_ == FilterType::LowPass ? lowD_[0]
                       : type_ == FilterType::BandPass ? bandD_[0] : h0;
        if (! steep_)
            return sat (y * comp12D_);

        const double s2In = stage1PrevD_;
        stage1PrevD_ = y;
        lowD_[1] = sat (lowD_[1] + fD_ * bandD_[1]);
        const double h1 = sat (2.0 * qHalfD_ * s2In - sat (lowD_[1] + 2.0 * qHalfD_ * bandD_[1]));
        bandD_[1] = sat (bandD_[1] + fD_ * h1);
        return type_ == FilterType::LowPass ? lowD_[1]
             : type_ == FilterType::BandPass ? bandD_[1] : h1;
    }

private:
    static TRANCERA_FORCE_INLINE Q23 stepTowardsQ15 (Q23 cur, Q23 target, std::int32_t alphaQ15, Q23 lo, Q23 hi) noexcept
    {
        const std::int32_t diff = target - cur;
        if (diff == 0)
            return cur;
        std::int32_t step = mulQ15 (diff, alphaQ15);
        if (step == 0)
            step = diff > 0 ? 1 : -1;
        return std::clamp (cur + step, lo, hi);
    }

    template <bool Steep, FilterType Type>
    void runBlockImpl (Q23* buf, int n) noexcept
    {
        Q23 low0 = low_[0], band0 = band_[0], low1 = low_[1], band1 = band_[1], s1Prev = stage1Prev_;
        std::int32_t fQ15 = fQ15_, qQ15 = qQ15_;
        const std::int32_t compQ15 = comp12Q15_;
        Q23 fCur = f_, qCur = qHalf_;
        bool fMob = fMoving_, qMob = qMoving_;
        const Q23 fTgt = fTarget_, qTgt = qHalfTarget_;
        const std::int32_t fAQ15 = fAlphaQ15_, qAQ15 = qAlphaQ15_;

        for (int i = 0; i < n; ++i)
        {
            if (fMob)
            {
                fCur = stepTowardsQ15 (fCur, fTgt, fAQ15, 8192, kQ23Max);
                fQ15 = fCur >> 8;
                fMob = fCur != fTgt;
            }
            if (qMob)
            {
                qCur = stepTowardsQ15 (qCur, qTgt, qAQ15, 0, kQ23One >> 1);
                qQ15 = qCur >> 8;
                qMob = qCur != qTgt;
            }

            low0 = sat24 (low0 + mulQ15 (band0, fQ15));
            const Q23 h0 = sat24 (buf[i] - sat24 (low0 + mulQ15x2 (band0, qQ15)));
            band0 = sat24 (band0 + mulQ15 (h0, fQ15));
            const Q23 y = Type == FilterType::LowPass ? low0 : (Type == FilterType::BandPass ? band0 : h0);
            if constexpr (! Steep)
            {
                buf[i] = sat24 (mulQ15 (y, compQ15));
            }
            else
            {
                const Q23 stage2In = s1Prev;
                s1Prev = y;
                low1 = sat24 (low1 + mulQ15 (band1, fQ15));
                const Q23 h1 = sat24 (mulQ15x2 (stage2In, qQ15) - sat24 (low1 + mulQ15x2 (band1, qQ15)));
                band1 = sat24 (band1 + mulQ15 (h1, fQ15));
                buf[i] = Type == FilterType::LowPass ? low1 : (Type == FilterType::BandPass ? band1 : h1);
            }
        }
        low_[0] = low0; band_[0] = band0; low_[1] = low1; band_[1] = band1; stage1Prev_ = s1Prev;
        f_ = fCur; qHalf_ = qCur; fQ15_ = fQ15; qQ15_ = qQ15; fMoving_ = fMob; qMoving_ = qMob;
    }

    template <bool Steep, FilterType Type>
    static void run4BlockImpl (Filter* const f[4], Q23* const bufs[4], int n) noexcept
    {
        Int32x4 low0 = Int32x4::make (f[0]->low_[0], f[1]->low_[0], f[2]->low_[0], f[3]->low_[0]);
        Int32x4 band0 = Int32x4::make (f[0]->band_[0], f[1]->band_[0], f[2]->band_[0], f[3]->band_[0]);
        Int32x4 low1 = Int32x4::make (f[0]->low_[1], f[1]->low_[1], f[2]->low_[1], f[3]->low_[1]);
        Int32x4 band1 = Int32x4::make (f[0]->band_[1], f[1]->band_[1], f[2]->band_[1], f[3]->band_[1]);
        Int32x4 s1Prev = Int32x4::make (f[0]->stage1Prev_, f[1]->stage1Prev_, f[2]->stage1Prev_, f[3]->stage1Prev_);

        Int32x4 fQ15 = Int32x4::make (f[0]->fQ15_, f[1]->fQ15_, f[2]->fQ15_, f[3]->fQ15_);
        Int32x4 qQ15 = Int32x4::make (f[0]->qQ15_, f[1]->qQ15_, f[2]->qQ15_, f[3]->qQ15_);

        const bool fAny = f[0]->fMoving_ || f[1]->fMoving_ || f[2]->fMoving_ || f[3]->fMoving_;
        const bool qAny = f[0]->qMoving_ || f[1]->qMoving_ || f[2]->qMoving_ || f[3]->qMoving_;
        std::array<Q23, 4> fCur { f[0]->f_, f[1]->f_, f[2]->f_, f[3]->f_ };
        std::array<Q23, 4> qCur { f[0]->qHalf_, f[1]->qHalf_, f[2]->qHalf_, f[3]->qHalf_ };
        const std::array<Q23, 4> fTgt { f[0]->fTarget_, f[1]->fTarget_, f[2]->fTarget_, f[3]->fTarget_ };
        const std::array<Q23, 4> qTgt { f[0]->qHalfTarget_, f[1]->qHalfTarget_, f[2]->qHalfTarget_, f[3]->qHalfTarget_ };

        const bool compAny = ! Steep && (f[0]->compMoving_ || f[1]->compMoving_ || f[2]->compMoving_ || f[3]->compMoving_);
        std::array<Q23, 4> compCur { f[0]->comp12_, f[1]->comp12_, f[2]->comp12_, f[3]->comp12_ };
        const std::array<Q23, 4> compTgt { f[0]->comp12Target_, f[1]->comp12Target_, f[2]->comp12Target_, f[3]->comp12Target_ };
        Int32x4 compQ15 = Int32x4::make (f[0]->comp12Q15_, f[1]->comp12Q15_, f[2]->comp12Q15_, f[3]->comp12Q15_);

        for (int i = 0; i < n; ++i)
        {
            if (fAny)
            {
                for (int k = 0; k < 4; ++k)
                    if (fCur[static_cast<std::size_t> (k)] != fTgt[static_cast<std::size_t> (k)])
                        fCur[static_cast<std::size_t> (k)] = stepTowardsQ15 (fCur[static_cast<std::size_t> (k)], fTgt[static_cast<std::size_t> (k)], f[k]->fAlphaQ15_, 8192, kQ23Max);
                fQ15 = Int32x4::make (fCur[0] >> 8, fCur[1] >> 8, fCur[2] >> 8, fCur[3] >> 8);
            }
            if (qAny)
            {
                for (int k = 0; k < 4; ++k)
                    if (qCur[static_cast<std::size_t> (k)] != qTgt[static_cast<std::size_t> (k)])
                        qCur[static_cast<std::size_t> (k)] = stepTowardsQ15 (qCur[static_cast<std::size_t> (k)], qTgt[static_cast<std::size_t> (k)], f[k]->qAlphaQ15_, 0, kQ23One >> 1);
                qQ15 = Int32x4::make (qCur[0] >> 8, qCur[1] >> 8, qCur[2] >> 8, qCur[3] >> 8);
            }

            const Int32x4 x = Int32x4::make (bufs[0][i], bufs[1][i], bufs[2][i], bufs[3][i]);
            low0 = sat24x4 (low0 + mulQ15x4 (band0, fQ15));
            const Int32x4 h0 = sat24x4 (x - sat24x4 (low0 + mulQ15x2x4 (band0, qQ15)));
            band0 = sat24x4 (band0 + mulQ15x4 (h0, fQ15));
            const Int32x4 y = Type == FilterType::LowPass ? low0 : (Type == FilterType::BandPass ? band0 : h0);

            Int32x4 out;
            if constexpr (! Steep)
            {
                if (compAny)
                {
                    for (int k = 0; k < 4; ++k)
                        if (compCur[static_cast<std::size_t> (k)] != compTgt[static_cast<std::size_t> (k)])
                            compCur[static_cast<std::size_t> (k)] = stepTowardsQ15 (compCur[static_cast<std::size_t> (k)], compTgt[static_cast<std::size_t> (k)], f[k]->qAlphaQ15_, 0, kQ23One);
                    compQ15 = Int32x4::make (compCur[0] >> 8, compCur[1] >> 8, compCur[2] >> 8, compCur[3] >> 8);
                }
                out = sat24x4 (mulQ15x4 (y, compQ15));
            }
            else
            {
                const Int32x4 stage2In = s1Prev;
                s1Prev = y;
                low1 = sat24x4 (low1 + mulQ15x4 (band1, fQ15));
                const Int32x4 h1 = sat24x4 (mulQ15x2x4 (stage2In, qQ15) - sat24x4 (low1 + mulQ15x2x4 (band1, qQ15)));
                band1 = sat24x4 (band1 + mulQ15x4 (h1, fQ15));
                out = Type == FilterType::LowPass ? low1 : (Type == FilterType::BandPass ? band1 : h1);
            }
            bufs[0][i] = out[0];
            bufs[1][i] = out[1];
            bufs[2][i] = out[2];
            bufs[3][i] = out[3];
        }

        for (int k = 0; k < 4; ++k)
        {
            f[k]->low_[0] = low0[k]; f[k]->band_[0] = band0[k];
            f[k]->low_[1] = low1[k]; f[k]->band_[1] = band1[k];
            f[k]->stage1Prev_ = s1Prev[k];
            if (fAny && f[k]->fMoving_)
            {
                f[k]->f_ = fCur[static_cast<std::size_t> (k)];
                f[k]->fQ15_ = fQ15[k];
                f[k]->fMoving_ = fCur[static_cast<std::size_t> (k)] != fTgt[static_cast<std::size_t> (k)];
            }
            if (qAny && f[k]->qMoving_)
            {
                f[k]->qHalf_ = qCur[static_cast<std::size_t> (k)];
                f[k]->qQ15_ = qQ15[k];
                f[k]->qMoving_ = qCur[static_cast<std::size_t> (k)] != qTgt[static_cast<std::size_t> (k)];
            }
            if constexpr (! Steep)
            {
                if (compAny && f[k]->compMoving_)
                {
                    f[k]->comp12_ = compCur[static_cast<std::size_t> (k)];
                    f[k]->comp12Q15_ = compQ15[k];
                    f[k]->compMoving_ = compCur[static_cast<std::size_t> (k)] != compTgt[static_cast<std::size_t> (k)];
                }
            }
        }
    }

    std::array<Q23, 2> low_ {}, band_ {};
    Q23 stage1Prev_ { 0 };
    Q23 oldLow1_ { 0 }, oldBand1_ { 0 }, oldStage1Prev_ { 0 };
    std::int32_t fQ15_ { 1280 }, qQ15_ { 16384 }, comp12Q15_ { 32768 };
    std::int32_t fAlphaQ15_ { 64 }, qAlphaQ15_ { 64 };
    Q23 f_ { 327680 }, fTarget_ { 327680 };
    Q23 qHalf_ { kQ23One >> 1 }, qHalfTarget_ { kQ23One >> 1 };
    Q23 comp12_ { kQ23Max }, comp12Target_ { kQ23Max };
    FilterType type_ { FilterType::LowPass }, prevType_ { FilterType::LowPass };
    int modeFade_ { 0 };
    bool steep_ { true }, prevSteep_ { true };
    bool fMoving_ { false }, qMoving_ { false }, compMoving_ { false }, fresh_ { true };

    std::array<double, 2> lowD_ {}, bandD_ {};
    double stage1PrevD_ { 0.0 };
    double fD_ { 5.0 / 128.0 }, fTargetD_ { 5.0 / 128.0 }, fSmoothD_ { 1.0 / 512.0 };
    double qHalfD_ { 0.5 }, qHalfTargetD_ { 0.5 }, qSmoothD_ { 1.0 / 512.0 }, comp12D_ { 1.0 };
    bool freshD_ { true };
};
} // namespace trancera
