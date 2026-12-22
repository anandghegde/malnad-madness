#pragma once

#include "SimConfig.h"
#include <array>
#include <cstdint>

namespace mm::sim {

enum class ECalloutTier : uint8_t {
    None = 0,
    Chennagide,    // Small combo
    Bombaat,       // Medium combo
    Sakkath,       // Big combo
    Dhool,         // Huge combo
    MalnadMadness  // Legendary combo
};

enum class ECalloutLanguage : uint8_t {
    Kannada = 0,
    English,
    Mix
};

enum class EStuntKind : uint8_t {
    None = 0,
    AirTrick,
    Backflip,
    Frontflip,
    Spin360,
    Whip,
    Scrub,
    WallRide,
    WheelieManual,
    Stoppie,
    PreloadPop,
    SketchySave
};

struct FStuntScoringConfig {
    float BaseAirTrickPoints = 400.0f;
    float TrickHoldPointsPerSec = 280.0f;
    float MaxTrickHoldScoredSec = 3.0f;
    float LateHoldRiskBonusPoints = 180.0f;
    float BackflipPoints = 750.0f;
    float FrontflipPoints = 850.0f;
    float Spin360Points = 650.0f;
    float WhipPoints = 500.0f;
    float ScrubPoints = 350.0f;
    float WallRidePointsPerSec = 420.0f;
    float WheeliePointsPerSec = 240.0f;
    float StoppiePointsPerSec = 260.0f;
    float PreloadPopPoints = 120.0f;
    float SketchySaveBonusPoints = 450.0f;

    float RepeatDecayFactor = 0.65f;       // Diminishing returns per repeat in combo
    float MinRepeatFactor = 0.15f;
    int32_t MaxComboMultiplier = 12;
    float ComboGraceWindowSec = 0.45f;     // Window to continue combo via manual/wheelie or relaunch
    float SketchySaveHoldSec = 0.60f;      // Upright recovery hold required for Sketchy Save bonus

    float PerfectLandingMult = 1.25f;
    float GoodLandingMult = 1.00f;
    float SketchyLandingMult = 1.15f;

    // Gaali meter & Full Gaali! Flow State (STN-08)
    float GaaliPerAirSec = 10.0f;
    float GaaliPerTrick = 14.0f;
    float GaaliPerPerfectLanding = 18.0f;
    float GaaliPerWallRideSec = 12.0f;
    float GaaliIdleDecayPerSec = 4.0f;
    float FullGaaliDurationSec = 12.0f;
    float FullGaaliScoreMultiplier = 2.0f;

    // Score thresholds for Kannada hype callout tiers
    int32_t TierChennagideScore = 500;
    int32_t TierBombaatScore = 1800;
    int32_t TierSakkathScore = 4500;
    int32_t TierDhoolScore = 9000;
    int32_t TierMalnadMadnessScore = 16000;
};

struct FStuntHistoryEntry {
    EStuntKind Kind = EStuntKind::None;
    uint16_t TrickId = 0;
    uint8_t Count = 0;
};

struct FComboState {
    int32_t TotalBankedScore = 0;
    float PendingBaseScore = 0.0f;
    int32_t ComboMultiplier = 1;
    int32_t UniqueStuntCount = 0;
    float LandingQualityMult = 1.0f;
    float ComboGraceTimer = 0.0f;
    bool bComboActive = false;

    // Live airborne / maneuver accumulators
    uint16_t TrackedTrickId = 0;
    float TrackedTrickHoldSec = 0.0f;
    bool bTrackedTrickAwarded = false;
    float AirPitchAccumRad = 0.0f;
    float AirYawAccumRad = 0.0f;
    float PeakWhipYawRad = 0.0f;
    bool bWhipArmed = false;
    bool bScrubAwardedThisAir = false;
    float WallRideAccumSec = 0.0f;
    float WallRideBankedSec = 0.0f;
    float WheelieAccumSec = 0.0f;
    float StoppieAccumSec = 0.0f;
    float SketchySaveTimer = 0.0f;
    bool bSketchySavePending = false;

    // Gaali meter & Flow State
    float GaaliMeter = 0.0f;               // [0..100]
    float FullGaaliRemainingSec = 0.0f;    // >0 while Full Gaali! is active

    ECalloutTier HighestTierThisCombo = ECalloutTier::None;
    ECalloutTier LastBankedTier = ECalloutTier::None;

    std::array<FStuntHistoryEntry, 16> History{};
    uint8_t HistoryCount = 0;
};

struct FStuntStepEvents {
    bool bStuntScoredThisStep = false;
    EStuntKind LastStuntKind = EStuntKind::None;
    uint16_t LastTrickId = 0;
    float PointsAddedRaw = 0.0f;

    bool bComboBanked = false;
    int32_t BankedScoreDelta = 0;
    bool bComboBailed = false;

    bool bSketchySaveConfirmed = false;
    bool bFullGaaliTriggered = false;
    bool bFullGaaliEnded = false;
    ECalloutTier CalloutTier = ECalloutTier::None;
};

class MMBIKESIMCORE_API StuntSystem {
public:
    static FStuntScoringConfig MakeDefaultScoringConfig();

    static const char* GetCalloutText(ECalloutTier Tier, ECalloutLanguage Lang = ECalloutLanguage::Kannada);

    static ECalloutTier EvaluateCalloutTier(int32_t EffectiveScore, const FStuntScoringConfig& Cfg);

    static int32_t ComputeProjectedComboScore(const FComboState& Combo, const FStuntScoringConfig& Cfg);

    // Advances stunt tracking, combo chaining, diminishing returns, landing multipliers,
    // Sketchy Save hold timer, and Full Gaali! Flow State (syncing StateFlag::FullGaali).
    static FStuntStepEvents Step(
        FComboState& InOutCombo,
        FSimState& InOutSimState,
        const FSimStepEvents& SimEvents,
        const FSimConfig& SimCfg,
        const FStuntScoringConfig& ScoreCfg,
        float Dt = kSimDt);
};

} // namespace mm::sim
