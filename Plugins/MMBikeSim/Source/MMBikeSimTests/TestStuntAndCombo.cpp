#include "TestHarness.h"
#include "TestTerrains.h"
#include "BikeSimulator.h"
#include "StuntSystem.h"
#include "TerrainProxy.h"
#include <cstring>

using namespace mm::sim;
using namespace mm::test;

MM_TEST("StuntSystem_All5TricksVarietyBeatsRepeats") {
    const FSimConfig SimCfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
    const FStuntScoringConfig ScoreCfg = StuntSystem::MakeDefaultScoringConfig();
    FlatTerrain HighAir{}; HighAir.HeightZ = -500.0f;

    auto RunAirSequence = [&](const std::array<uint16_t, 5>& TrickIds) {
        FSimState S = BikeSimulator::MakeInitialState({0, 0, 50}, Quat::Identity(), SimCfg);
        FComboState C{};
        for (uint16_t Id : TrickIds) {
            // Hold trick 0.45s then release 0.35s to recover cleanly
            for (int i = 0; i < 108; ++i) {
                FSimInput In{}; In.RequestedTrickId = Id; In.bHoldTrick = 1;
                const auto Ev = BikeSimulator::Step(S, In, SimCfg, HighAir, kSimDt);
                StuntSystem::Step(C, S, Ev, SimCfg, ScoreCfg, kSimDt);
            }
            for (int i = 0; i < 84; ++i) {
                FSimInput In{};
                const auto Ev = BikeSimulator::Step(S, In, SimCfg, HighAir, kSimDt);
                StuntSystem::Step(C, S, Ev, SimCfg, ScoreCfg, kSimDt);
            }
        }
        return C;
    };

    const FComboState Varied = RunAirSequence({1, 2, 3, 4, 5}); // BackflipTuck, Superman, Namaskara, Cordova, HuliPounce
    const FComboState Repeated = RunAirSequence({2, 2, 2, 2, 2}); // Repeating Superman 5x

    MM_CHECK(Varied.UniqueStuntCount >= 5);
    MM_CHECK(Varied.ComboMultiplier > Repeated.ComboMultiplier);
    MM_CHECK(StuntSystem::ComputeProjectedComboScore(Varied, ScoreCfg) >
             StuntSystem::ComputeProjectedComboScore(Repeated, ScoreCfg) * 2);
}

MM_TEST("StuntSystem_BackflipWhipAndCalloutTiers") {
    const FSimConfig SimCfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
    const FStuntScoringConfig ScoreCfg = StuntSystem::MakeDefaultScoringConfig();

    // Test Backflip detection from sustained negative pitch rate
    FSimState S = BikeSimulator::MakeInitialState({0, 0, 30}, Quat::Identity(), SimCfg);
    S.AngularVel = {0.0f, -6.5f, 0.0f}; // Backflip rotation (-Y)
    FComboState C{};
    FSimStepEvents DummyEv{};
    bool bBackflipScored = false;
    for (int i = 0; i < 240; ++i) {
        const auto StEv = StuntSystem::Step(C, S, DummyEv, SimCfg, ScoreCfg, kSimDt);
        if (StEv.bStuntScoredThisStep && StEv.LastStuntKind == EStuntKind::Backflip) {
            bBackflipScored = true;
            break;
        }
    }
    MM_CHECK(bBackflipScored);

    // Test Whip detection (throw yaw 55 deg sideways, straighten back to 5 deg)
    FSimState SWhip = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::FromAxisAngle({0, 0, 1}, 55.0f * kDegToRad), SimCfg);
    SWhip.LinearVel = {18.0f, 0.0f, 0.0f};
    FComboState CWhip{};
    StuntSystem::Step(CWhip, SWhip, DummyEv, SimCfg, ScoreCfg, kSimDt);
    MM_CHECK(CWhip.bWhipArmed);

    SWhip.Orientation = Quat::FromAxisAngle({0, 0, 1}, 5.0f * kDegToRad);
    const auto WhipEv = StuntSystem::Step(CWhip, SWhip, DummyEv, SimCfg, ScoreCfg, kSimDt);
    MM_CHECK(WhipEv.bStuntScoredThisStep && WhipEv.LastStuntKind == EStuntKind::Whip);

    // Kannada / English / Mix callout text check
    MM_CHECK(StuntSystem::EvaluateCalloutTier(600, ScoreCfg) == ECalloutTier::Chennagide);
    MM_CHECK(StuntSystem::EvaluateCalloutTier(2000, ScoreCfg) == ECalloutTier::Bombaat);
    MM_CHECK(StuntSystem::EvaluateCalloutTier(5000, ScoreCfg) == ECalloutTier::Sakkath);
    MM_CHECK(StuntSystem::EvaluateCalloutTier(10000, ScoreCfg) == ECalloutTier::Dhool);
    MM_CHECK(StuntSystem::EvaluateCalloutTier(20000, ScoreCfg) == ECalloutTier::MalnadMadness);
    MM_CHECK(std::strcmp(StuntSystem::GetCalloutText(ECalloutTier::MalnadMadness, ECalloutLanguage::Kannada), "MALNAD MADNESS!") == 0);
    MM_CHECK(std::strcmp(StuntSystem::GetCalloutText(ECalloutTier::Sakkath, ECalloutLanguage::Kannada), "Sakkath!") == 0);
    MM_CHECK(std::strcmp(StuntSystem::GetCalloutText(ECalloutTier::Bombaat, ECalloutLanguage::English), "Fantastic!") == 0);
}

MM_TEST("StuntSystem_LandingGradesSketchySaveAndBailReset") {
    const FSimConfig SimCfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
    const FStuntScoringConfig ScoreCfg = StuntSystem::MakeDefaultScoringConfig();

    // 1. Sketchy Save awards risk bonus after holding upright for 0.6s, then banks combo
    FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.5f}, Quat::Identity(), SimCfg);
    S.FrontWheel.bGrounded = 1;
    S.RearWheel.bGrounded = 1;
    FComboState C{};
    C.bComboActive = true;
    C.PendingBaseScore = 1000.0f;
    C.ComboMultiplier = 2;
    C.UniqueStuntCount = 1;

    FSimStepEvents LandEv{};
    LandEv.LandingGrade = ELandingGrade::SketchySave;
    StuntSystem::Step(C, S, LandEv, SimCfg, ScoreCfg, kSimDt);
    MM_CHECK(C.bSketchySavePending);

    bool bConfirmed = false;
    bool bBanked = false;
    FSimStepEvents GroundEv{};
    for (int i = 0; i < 360; ++i) { // 1.5s upright
        const auto Ev = StuntSystem::Step(C, S, GroundEv, SimCfg, ScoreCfg, kSimDt);
        if (Ev.bSketchySaveConfirmed) bConfirmed = true;
        if (Ev.bComboBanked) { bBanked = true; break; }
    }
    MM_CHECK(bConfirmed);
    MM_CHECK(bBanked);
    MM_CHECK(C.TotalBankedScore > 3000); // Includes SketchySave bonus + 1.15x multiplier + variety mult

    // 2. Bail resets unbanked combo completely
    FComboState CBail{};
    CBail.bComboActive = true;
    CBail.PendingBaseScore = 5000.0f;
    CBail.ComboMultiplier = 4;
    FSimStepEvents BailEv{};
    BailEv.LandingGrade = ELandingGrade::Bail;
    BailEv.bBailedThisStep = true;
    const auto Res = StuntSystem::Step(CBail, S, BailEv, SimCfg, ScoreCfg, kSimDt);
    MM_CHECK(Res.bComboBailed);
    MM_CHECK(!CBail.bComboActive);
    MM_CHECK_NEAR(CBail.PendingBaseScore, 0.0f, 1e-5f);
    MM_CHECK(CBail.TotalBankedScore == 0);
}

MM_TEST("StuntSystem_AirToWheelieChainAndFullGaaliSimPure") {
    const FSimConfig SimCfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
    const FStuntScoringConfig ScoreCfg = StuntSystem::MakeDefaultScoringConfig();

    // Air-to-ground wheelie keeps combo open past normal grace window and adds wheelie points
    FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.5f}, Quat::FromAxisAngle({0, 1, 0}, -20.0f * kDegToRad), SimCfg);
    S.LinearVel = {10.0f, 0.0f, 0.0f};
    S.FrontWheel.bGrounded = 0;
    S.RearWheel.bGrounded = 1;
    S.Flags |= StateFlag::SimPure; // Verify SimPure stays intact when Full Gaali triggers

    FComboState C{};
    C.bComboActive = true;
    C.PendingBaseScore = 1000.0f;
    C.ComboMultiplier = 2;
    C.UniqueStuntCount = 1;
    C.GaaliMeter = 98.0f; // Almost full -> wheelie will push it to 100 -> Full Gaali!

    bool bWheelieScored = false;
    bool bFullGaaliTriggered = false;
    FSimStepEvents Ev{};
    for (int i = 0; i < 180; ++i) { // 0.75s (> 0.45s grace window)
        const auto StEv = StuntSystem::Step(C, S, Ev, SimCfg, ScoreCfg, kSimDt);
        if (StEv.bStuntScoredThisStep && StEv.LastStuntKind == EStuntKind::WheelieManual) bWheelieScored = true;
        if (StEv.bFullGaaliTriggered) bFullGaaliTriggered = true;
    }
    MM_CHECK(bWheelieScored);
    MM_CHECK(bFullGaaliTriggered);
    MM_CHECK(C.bComboActive); // Still chaining, did not prematurely bank!
    MM_CHECK((S.Flags & StateFlag::FullGaali) != 0);
    MM_CHECK((S.Flags & StateFlag::SimPure) != 0);

    // Put front wheel down and bank under 2x Full Gaali surge
    const int32_t ProjectedFlowScore = StuntSystem::ComputeProjectedComboScore(C, ScoreCfg);
    S.Orientation = Quat::Identity();
    S.FrontWheel.bGrounded = 1;
    bool bBanked = false;
    for (int i = 0; i < 180; ++i) {
        const auto StEv = StuntSystem::Step(C, S, Ev, SimCfg, ScoreCfg, kSimDt);
        if (StEv.bComboBanked) {
            bBanked = true;
            MM_CHECK(StEv.BankedScoreDelta == ProjectedFlowScore);
            break;
        }
    }
    MM_CHECK(bBanked);
    MM_CHECK(C.TotalBankedScore >= 6000); // 2x Full Gaali multiplier applied
}

MM_TEST("StuntSystem_EndToEndBVHRampLaunchTrickAndCleanBank") {
    // Full Phase 0 integration: FCachedTerrainProxy heightfield + BVH ramp -> preload pop -> Superman -> clean landing -> banked combo
    FSimConfig SimCfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Arcade);
    const FStuntScoringConfig ScoreCfg = StuntSystem::MakeDefaultScoringConfig();

    FCachedTerrainProxy Proxy{};
    Proxy.Heightfield.Init(-10.0f, -15.0f, 1.0f, 120, 31, ESurfaceType::DryLaterite, 0.0f);
    std::vector<FStuntTriangle> Tris;
    // Smooth 2-stage kicker (5 deg transition into 12 deg lip) + downslope FMX landing ramp
    FLocalStuntBVH::AppendRamp(Tris, 10.0f, 16.0f, 0.0f, 4.0f, 0.0f, 0.6f, ESurfaceType::Wood);
    FLocalStuntBVH::AppendRamp(Tris, 16.0f, 24.0f, 0.0f, 4.0f, 0.6f, 2.3f, ESurfaceType::Wood);
    FLocalStuntBVH::AppendRamp(Tris, 44.0f, 62.0f, 0.0f, 5.0f, 2.5f, 0.0f, ESurfaceType::DryLaterite);
    Proxy.StuntBVH.Build(std::move(Tris));

    FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 0.50f}, Quat::Identity(), SimCfg);
    S.LinearVel = {19.0f, 0.0f, 0.0f};
    S.FrontWheel.SpinRate = 19.0f / SimCfg.Bike.FrontSusp.WheelRadiusM;
    S.RearWheel.SpinRate = 19.0f / SimCfg.Bike.RearSusp.WheelRadiusM;

    FComboState Combo{};
    bool bSawPop = false;
    bool bSawTrick = false;
    bool bBanked = false;

    for (int i = 0; i < 240 * 5; ++i) {
        FSimInput In{};
        In.Throttle = (S.Position.X < 24.0f) ? 0.65f : 0.0f;
        // Charge Arcade preload on ramp face, release right before lip
        if (S.Position.X >= 17.0f && S.Position.X < 22.8f) {
            In.bPreloadButton = 1;
        }
        // Hold Superman mid-air while ascending & near apex, then release early to re-grip cleanly before touchdown
        if (S.AirTime > 0.12f && S.AirTime < 0.65f) {
            In.RequestedTrickId = 2; // Superman
            In.bHoldTrick = 1;
        }

        const auto SimEv = BikeSimulator::Step(S, In, SimCfg, Proxy, kSimDt);
        const auto StEv = StuntSystem::Step(Combo, S, SimEv, SimCfg, ScoreCfg, kSimDt);
        if (SimEv.bPreloadPopped) bSawPop = true;
        if (StEv.bStuntScoredThisStep && StEv.LastStuntKind == EStuntKind::AirTrick && StEv.LastTrickId == 2) {
            bSawTrick = true;
        }
        if (StEv.bComboBanked) {
            bBanked = true;
            break;
        }
    }

    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(bSawPop);
    MM_CHECK(bSawTrick);
    MM_CHECK(bBanked);
    MM_CHECK(Combo.TotalBankedScore >= 1000);
}
