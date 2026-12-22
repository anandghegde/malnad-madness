#include "StuntSystem.h"
#include <algorithm>
#include <cmath>

namespace mm::sim {

namespace {

void ResetAirAccumulators(FComboState& C) {
    C.TrackedTrickId = 0;
    C.TrackedTrickHoldSec = 0.0f;
    C.bTrackedTrickAwarded = false;
    C.AirPitchAccumRad = 0.0f;
    C.AirYawAccumRad = 0.0f;
    C.PeakWhipYawRad = 0.0f;
    C.bWhipArmed = false;
    C.bScrubAwardedThisAir = false;
}

void ResetCombo(FComboState& C) {
    C.PendingBaseScore = 0.0f;
    C.ComboMultiplier = 1;
    C.UniqueStuntCount = 0;
    C.LandingQualityMult = 1.0f;
    C.ComboGraceTimer = 0.0f;
    C.bComboActive = false;
    C.WallRideAccumSec = 0.0f;
    C.WallRideBankedSec = 0.0f;
    C.WheelieAccumSec = 0.0f;
    C.StoppieAccumSec = 0.0f;
    C.SketchySaveTimer = 0.0f;
    C.bSketchySavePending = false;
    C.HighestTierThisCombo = ECalloutTier::None;
    C.HistoryCount = 0;
    ResetAirAccumulators(C);
}

void AwardStunt(
    FComboState& Combo,
    FStuntStepEvents& OutEv,
    const FStuntScoringConfig& Cfg,
    EStuntKind Kind,
    uint16_t TrickId,
    float BasePoints,
    float GaaliGain,
    bool bCountTowardsVariety = true) {
    if (BasePoints <= 0.0f) return;

    // Look up repeat history in current combo for diminishing returns (STN-03)
    uint8_t PriorCount = 0;
    int FoundIdx = -1;
    for (uint8_t i = 0; i < Combo.HistoryCount; ++i) {
        if (Combo.History[i].Kind == Kind && Combo.History[i].TrickId == TrickId) {
            PriorCount = Combo.History[i].Count;
            FoundIdx = static_cast<int>(i);
            break;
        }
    }

    float RepeatScale = 1.0f;
    if (PriorCount > 0) {
        RepeatScale = std::max(Cfg.MinRepeatFactor, std::pow(Cfg.RepeatDecayFactor, static_cast<float>(PriorCount)));
    }

    if (FoundIdx >= 0) {
        if (Combo.History[FoundIdx].Count < 255) {
            ++Combo.History[FoundIdx].Count;
        }
    } else if (Combo.HistoryCount < Combo.History.size()) {
        Combo.History[Combo.HistoryCount++] = {Kind, TrickId, 1};
    }

    if (PriorCount == 0 && bCountTowardsVariety) {
        ++Combo.UniqueStuntCount;
        Combo.ComboMultiplier = std::min(Cfg.MaxComboMultiplier, 1 + Combo.UniqueStuntCount);
    }

    const float Added = BasePoints * RepeatScale;
    Combo.PendingBaseScore += Added;
    Combo.bComboActive = true;
    Combo.ComboGraceTimer = Cfg.ComboGraceWindowSec;

    if (Combo.FullGaaliRemainingSec <= 0.0f && GaaliGain > 0.0f) {
        Combo.GaaliMeter = Clamp(Combo.GaaliMeter + GaaliGain, 0.0f, 100.0f);
    }

    OutEv.bStuntScoredThisStep = true;
    OutEv.LastStuntKind = Kind;
    OutEv.LastTrickId = TrickId;
    OutEv.PointsAddedRaw += Added;
}

} // namespace

FStuntScoringConfig StuntSystem::MakeDefaultScoringConfig() {
    return FStuntScoringConfig{};
}

const char* StuntSystem::GetCalloutText(ECalloutTier Tier, ECalloutLanguage Lang) {
    switch (Tier) {
        case ECalloutTier::Chennagide:
            if (Lang == ECalloutLanguage::English) return "Nice!";
            if (Lang == ECalloutLanguage::Mix) return "Chennagide! (Nice)";
            return "Chennagide!";
        case ECalloutTier::Bombaat:
            if (Lang == ECalloutLanguage::English) return "Fantastic!";
            if (Lang == ECalloutLanguage::Mix) return "Bombaat! (Fantastic)";
            return "Bombaat!";
        case ECalloutTier::Sakkath:
            if (Lang == ECalloutLanguage::English) return "Superb!";
            if (Lang == ECalloutLanguage::Mix) return "Sakkath! (Superb)";
            return "Sakkath!";
        case ECalloutTier::Dhool:
            if (Lang == ECalloutLanguage::English) return "Killer!";
            if (Lang == ECalloutLanguage::Mix) return "Dhool! (Killer)";
            return "Dhool!";
        case ECalloutTier::MalnadMadness:
            if (Lang == ECalloutLanguage::English) return "LEGENDARY!";
            return "MALNAD MADNESS!";
        case ECalloutTier::None:
        default:
            return "";
    }
}

ECalloutTier StuntSystem::EvaluateCalloutTier(int32_t EffectiveScore, const FStuntScoringConfig& Cfg) {
    if (EffectiveScore >= Cfg.TierMalnadMadnessScore) return ECalloutTier::MalnadMadness;
    if (EffectiveScore >= Cfg.TierDhoolScore) return ECalloutTier::Dhool;
    if (EffectiveScore >= Cfg.TierSakkathScore) return ECalloutTier::Sakkath;
    if (EffectiveScore >= Cfg.TierBombaatScore) return ECalloutTier::Bombaat;
    if (EffectiveScore >= Cfg.TierChennagideScore) return ECalloutTier::Chennagide;
    return ECalloutTier::None;
}

int32_t StuntSystem::ComputeProjectedComboScore(const FComboState& Combo, const FStuntScoringConfig& Cfg) {
    if (!Combo.bComboActive || Combo.PendingBaseScore <= 0.0f) return 0;
    const float FlowMult = (Combo.FullGaaliRemainingSec > 0.0f) ? Cfg.FullGaaliScoreMultiplier : 1.0f;
    const float Total = Combo.PendingBaseScore * static_cast<float>(Combo.ComboMultiplier) *
                        Combo.LandingQualityMult * FlowMult;
    return static_cast<int32_t>(std::lround(Total));
}

FStuntStepEvents StuntSystem::Step(
    FComboState& Combo,
    FSimState& SimState,
    const FSimStepEvents& SimEvents,
    const FSimConfig& /*SimCfg*/,
    const FStuntScoringConfig& ScoreCfg,
    float Dt) {
    FStuntStepEvents OutEv{};

    // 1. Bail / Crash immediately cancels unbanked combo and Full Gaali flow state
    const bool bBailed = SimEvents.bBailedThisStep ||
                         SimEvents.LandingGrade == ELandingGrade::Bail ||
                         ((SimState.Flags & StateFlag::Bailed) != 0);
    if (bBailed) {
        if (Combo.bComboActive) {
            OutEv.bComboBailed = true;
        }
        if (Combo.FullGaaliRemainingSec > 0.0f) {
            Combo.FullGaaliRemainingSec = 0.0f;
            OutEv.bFullGaaliEnded = true;
        }
        Combo.GaaliMeter = std::max(0.0f, Combo.GaaliMeter - 35.0f);
        SimState.Flags &= ~StateFlag::FullGaali;
        ResetCombo(Combo);
        return OutEv;
    }

    const bool bFrontGrounded = (SimState.FrontWheel.bGrounded != 0);
    const bool bRearGrounded = (SimState.RearWheel.bGrounded != 0);
    const bool bAnyGrounded = bFrontGrounded || bRearGrounded;
    const bool bBothGrounded = bFrontGrounded && bRearGrounded;

    // 2. Active Full Gaali! timer update (syncs StateFlag::FullGaali; SimPure is preserved untouched)
    if (Combo.FullGaaliRemainingSec > 0.0f) {
        Combo.FullGaaliRemainingSec = std::max(0.0f, Combo.FullGaaliRemainingSec - Dt);
        if (Combo.FullGaaliRemainingSec <= 0.0f) {
            SimState.Flags &= ~StateFlag::FullGaali;
            Combo.GaaliMeter = 0.0f;
            OutEv.bFullGaaliEnded = true;
        } else {
            SimState.Flags |= StateFlag::FullGaali;
        }
    } else {
        SimState.Flags &= ~StateFlag::FullGaali;
    }

    // 3. Pre-load Pop & Scrub events
    if (SimEvents.bPreloadPopped) {
        AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::PreloadPop, 0, ScoreCfg.PreloadPopPoints, 4.0f, false);
    }
    if (SimEvents.bScrubDetected && !Combo.bScrubAwardedThisAir) {
        Combo.bScrubAwardedThisAir = true;
        AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::Scrub, 0, ScoreCfg.ScrubPoints, 8.0f, true);
    }

    // 4. Airborne stunt tracking (5 Phase 0 tricks + Flips + 360 Spins + Whips)
    if (!bAnyGrounded) {
        if (Combo.FullGaaliRemainingSec <= 0.0f) {
            Combo.GaaliMeter = Clamp(Combo.GaaliMeter + ScoreCfg.GaaliPerAirSec * Dt, 0.0f, 100.0f);
        }
        if (Combo.bComboActive) {
            Combo.ComboGraceTimer = ScoreCfg.ComboGraceWindowSec;
        }

        // 4a. Parametric Air Trick hold/extend tracking (STN-01)
        if (SimState.ActiveTrickId != 0) {
            if (Combo.TrackedTrickId != SimState.ActiveTrickId) {
                // Flush previous trick if switching mid-air
                if (Combo.TrackedTrickId != 0 && !Combo.bTrackedTrickAwarded && Combo.TrackedTrickHoldSec >= 0.12f) {
                    const float HoldSec = std::min(Combo.TrackedTrickHoldSec, ScoreCfg.MaxTrickHoldScoredSec);
                    const float Pts = ScoreCfg.BaseAirTrickPoints + HoldSec * ScoreCfg.TrickHoldPointsPerSec;
                    AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::AirTrick, Combo.TrackedTrickId, Pts, ScoreCfg.GaaliPerTrick);
                }
                Combo.TrackedTrickId = SimState.ActiveTrickId;
                Combo.TrackedTrickHoldSec = 0.0f;
                Combo.bTrackedTrickAwarded = false;
            }
            if (SimState.TrickPhase >= 0.45f) {
                Combo.TrackedTrickHoldSec += Dt;
            }
        } else if (Combo.TrackedTrickId != 0) {
            if (!Combo.bTrackedTrickAwarded && Combo.TrackedTrickHoldSec >= 0.12f) {
                const float HoldSec = std::min(Combo.TrackedTrickHoldSec, ScoreCfg.MaxTrickHoldScoredSec);
                const float Pts = ScoreCfg.BaseAirTrickPoints + HoldSec * ScoreCfg.TrickHoldPointsPerSec;
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::AirTrick, Combo.TrackedTrickId, Pts, ScoreCfg.GaaliPerTrick);
            }
            Combo.TrackedTrickId = 0;
            Combo.TrackedTrickHoldSec = 0.0f;
            Combo.bTrackedTrickAwarded = false;
        }

        // 4b. Flips & 360 Spins (local angular velocity integration)
        const Vec3 OmegaLocal = SimState.Orientation.Unrotate(SimState.AngularVel);
        Combo.AirPitchAccumRad += OmegaLocal.Y * Dt;
        Combo.AirYawAccumRad += OmegaLocal.Z * Dt;

        constexpr float kFlipThresholdRad = 300.0f * kDegToRad;
        if (Combo.AirPitchAccumRad <= -kFlipThresholdRad) {
            Combo.AirPitchAccumRad += kTwoPi;
            AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::Backflip, 0, ScoreCfg.BackflipPoints, 16.0f);
        } else if (Combo.AirPitchAccumRad >= kFlipThresholdRad) {
            Combo.AirPitchAccumRad -= kTwoPi;
            AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::Frontflip, 0, ScoreCfg.FrontflipPoints, 18.0f);
        }

        if (std::fabs(Combo.AirYawAccumRad) >= kFlipThresholdRad) {
            Combo.AirYawAccumRad -= std::copysign(kTwoPi, Combo.AirYawAccumRad);
            AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::Spin360, 0, ScoreCfg.Spin360Points, 14.0f);
        }

        // 4c. Whip detection: yaw sideways >= 40 deg relative to travel direction, straighten back <= 18 deg
        const Vec3 HorVel{SimState.LinearVel.X, SimState.LinearVel.Y, 0.0f};
        const float HorSpeed = Length(HorVel);
        if (HorSpeed > 4.0f) {
            const Vec3 BikeFwd = SimState.Orientation.Forward();
            const Vec3 HorFwd = Normalize({BikeFwd.X, BikeFwd.Y, 0.0f}, {1.0f, 0.0f, 0.0f});
            const float YawAngleRad = std::acos(Clamp(Dot(HorFwd, HorVel / HorSpeed), -1.0f, 1.0f));
            if (YawAngleRad > Combo.PeakWhipYawRad) {
                Combo.PeakWhipYawRad = YawAngleRad;
            }
            if (YawAngleRad >= 40.0f * kDegToRad) {
                Combo.bWhipArmed = true;
            } else if (Combo.bWhipArmed && YawAngleRad <= 18.0f * kDegToRad) {
                Combo.bWhipArmed = false;
                Combo.PeakWhipYawRad = 0.0f;
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::Whip, 0, ScoreCfg.WhipPoints, 12.0f);
            }
        }
    } else {
        // 5. Touchdown handling (flush any trick held right up to landing + apply landing quality grade)
        const bool bLandedThisStep = (SimEvents.LandingGrade != ELandingGrade::None);
        if (bLandedThisStep) {
            if (Combo.TrackedTrickId != 0 && !Combo.bTrackedTrickAwarded && Combo.TrackedTrickHoldSec >= 0.12f) {
                const float HoldSec = std::min(Combo.TrackedTrickHoldSec, ScoreCfg.MaxTrickHoldScoredSec);
                float Pts = ScoreCfg.BaseAirTrickPoints + HoldSec * ScoreCfg.TrickHoldPointsPerSec;
                // Late-hold risk bonus if trick was still finishing recovery on a clean touchdown
                if (SimState.ActiveTrickId != 0 && SimState.TrickPhase > 0.05f) {
                    Pts += ScoreCfg.LateHoldRiskBonusPoints;
                }
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::AirTrick, Combo.TrackedTrickId, Pts, ScoreCfg.GaaliPerTrick);
            }
            ResetAirAccumulators(Combo);

            if (SimEvents.LandingGrade == ELandingGrade::Perfect) {
                Combo.LandingQualityMult = std::max(Combo.LandingQualityMult, ScoreCfg.PerfectLandingMult);
                if (Combo.FullGaaliRemainingSec <= 0.0f) {
                    Combo.GaaliMeter = Clamp(Combo.GaaliMeter + ScoreCfg.GaaliPerPerfectLanding, 0.0f, 100.0f);
                }
            } else if (SimEvents.LandingGrade == ELandingGrade::Good) {
                Combo.LandingQualityMult = std::max(Combo.LandingQualityMult, ScoreCfg.GoodLandingMult);
            } else if (SimEvents.LandingGrade == ELandingGrade::SketchySave) {
                Combo.bSketchySavePending = true;
                Combo.SketchySaveTimer = ScoreCfg.SketchySaveHoldSec;
            }
            if (Combo.bComboActive) {
                Combo.ComboGraceTimer = ScoreCfg.ComboGraceWindowSec;
            }
        } else {
            // Ensure tiny hops (< 0.25 s) don't leak stale airborne pitch/yaw accumulators across ground rides
            ResetAirAccumulators(Combo);
        }

        // 5a. Sketchy Save upright hold timer (PHYSICS_SPEC §5.6: stay upright for 0.6 s)
        if (Combo.bSketchySavePending) {
            Combo.SketchySaveTimer -= Dt;
            if (Combo.SketchySaveTimer <= 0.0f) {
                Combo.bSketchySavePending = false;
                Combo.SketchySaveTimer = 0.0f;
                Combo.LandingQualityMult = std::max(Combo.LandingQualityMult, ScoreCfg.SketchyLandingMult);
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::SketchySave, 0, ScoreCfg.SketchySaveBonusPoints, 10.0f);
                OutEv.bSketchySaveConfirmed = true;
            }
        }

        // 5b. Ground maneuvers that build or chain combos (Wall-Ride, Wheelie/Manual, Stoppie)
        bool bSustainingGroundStunt = false;
        const float Speed = Length(SimState.LinearVel);

        if (SimEvents.bWallRideActive && Speed > 5.0f) {
            bSustainingGroundStunt = true;
            Combo.WallRideAccumSec += Dt;
            if (Combo.FullGaaliRemainingSec <= 0.0f) {
                Combo.GaaliMeter = Clamp(Combo.GaaliMeter + ScoreCfg.GaaliPerWallRideSec * Dt, 0.0f, 100.0f);
            }
            if (Combo.WallRideAccumSec - Combo.WallRideBankedSec >= 0.40f) {
                const float Chunk = Combo.WallRideAccumSec - Combo.WallRideBankedSec;
                Combo.WallRideBankedSec = Combo.WallRideAccumSec;
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::WallRide, 0,
                           Chunk * ScoreCfg.WallRidePointsPerSec, 0.0f, true);
            }
        } else {
            Combo.WallRideAccumSec = 0.0f;
            Combo.WallRideBankedSec = 0.0f;
        }

        const Vec3 Fwd = SimState.Orientation.Forward();
        if (bRearGrounded && !bFrontGrounded && Speed > 2.5f && Fwd.Z > 0.14f) {
            bSustainingGroundStunt = true;
            Combo.WheelieAccumSec += Dt;
            if (Combo.WheelieAccumSec >= 0.35f) {
                const float Chunk = Combo.WheelieAccumSec;
                Combo.WheelieAccumSec = 0.0f;
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::WheelieManual, 0,
                           Chunk * ScoreCfg.WheeliePointsPerSec, 3.0f, true);
            }
        } else {
            Combo.WheelieAccumSec = 0.0f;
        }

        if (bFrontGrounded && !bRearGrounded && Speed > 2.0f && Fwd.Z < -0.14f) {
            bSustainingGroundStunt = true;
            Combo.StoppieAccumSec += Dt;
            if (Combo.StoppieAccumSec >= 0.35f) {
                const float Chunk = Combo.StoppieAccumSec;
                Combo.StoppieAccumSec = 0.0f;
                AwardStunt(Combo, OutEv, ScoreCfg, EStuntKind::Stoppie, 0,
                           Chunk * ScoreCfg.StoppiePointsPerSec, 3.0f, true);
            }
        } else {
            Combo.StoppieAccumSec = 0.0f;
        }

        if (bSustainingGroundStunt && Combo.bComboActive) {
            Combo.ComboGraceTimer = ScoreCfg.ComboGraceWindowSec;
        }

        // 5c. Bank combo once both wheels are settled cleanly past grace window & Sketchy Save timer
        if (Combo.bComboActive && bBothGrounded && !bSustainingGroundStunt && !Combo.bSketchySavePending) {
            Combo.ComboGraceTimer -= Dt;
            if (Combo.ComboGraceTimer <= 0.0f) {
                const int32_t Banked = ComputeProjectedComboScore(Combo, ScoreCfg);
                Combo.TotalBankedScore += Banked;
                Combo.LastBankedTier = EvaluateCalloutTier(Banked, ScoreCfg);
                OutEv.bComboBanked = true;
                OutEv.BankedScoreDelta = Banked;
                OutEv.CalloutTier = Combo.LastBankedTier;
                ResetCombo(Combo);
            }
        } else if (!Combo.bComboActive && Combo.FullGaaliRemainingSec <= 0.0f) {
            Combo.GaaliMeter = std::max(0.0f, Combo.GaaliMeter - ScoreCfg.GaaliIdleDecayPerSec * Dt);
        }
    }

    // 6. Trigger Full Gaali! Flow State when Gaali meter hits 100
    if (Combo.FullGaaliRemainingSec <= 0.0f && Combo.GaaliMeter >= 100.0f) {
        Combo.FullGaaliRemainingSec = ScoreCfg.FullGaaliDurationSec;
        SimState.Flags |= StateFlag::FullGaali;
        OutEv.bFullGaaliTriggered = true;
    }

    // 7. Update live hype callout tier
    if (Combo.bComboActive) {
        const int32_t LiveScore = ComputeProjectedComboScore(Combo, ScoreCfg);
        const ECalloutTier LiveTier = EvaluateCalloutTier(LiveScore, ScoreCfg);
        if (static_cast<uint8_t>(LiveTier) > static_cast<uint8_t>(Combo.HighestTierThisCombo)) {
            Combo.HighestTierThisCombo = LiveTier;
        }
        OutEv.CalloutTier = Combo.HighestTierThisCombo;
    }

    return OutEv;
}

} // namespace mm::sim
