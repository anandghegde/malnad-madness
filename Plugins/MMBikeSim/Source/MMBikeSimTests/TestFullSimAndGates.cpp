#include "TestHarness.h"
#include "TestTerrains.h"
#include "BikeSimulator.h"
#include <algorithm>
#include <chrono>
#include <vector>

using namespace mm::sim;
using namespace mm::test;

MM_TEST("BikeSim_IdleSettlesStablyOnFlatGround") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FlatTerrain Terrain{};
    FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 0.52f}, Quat::Identity(), Cfg);
    FSimInput In{};

    for (int i = 0; i < 480; ++i) {
        BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
    }

    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(S.FrontWheel.bGrounded == 1);
    MM_CHECK(S.RearWheel.bGrounded == 1);
    MM_CHECK(S.Position.Z > 0.35f && S.Position.Z < 0.75f);
    MM_CHECK(Length(S.LinearVel) < 0.5f);
}

MM_TEST("BikeSim_AirGyroThrottleLiftsNoseAndBrakeDropsNose") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    FlatTerrain Terrain{};
    Terrain.HeightZ = -500.0f; // Pure mid-air test

    FSimState SRev = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), Cfg);
    SRev.RearWheel.SpinRate = 10.0f;
    SRev.EngineRPM = 8500.0f;
    FSimInput InRev{}; InRev.Throttle = 1.0f;

    FSimState SBrake = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), Cfg);
    SBrake.RearWheel.SpinRate = 90.0f;
    FSimInput InBrake{}; InBrake.RearBrake = 1.0f;

    for (int i = 0; i < 60; ++i) {
        BikeSimulator::Step(SRev, InRev, Cfg, Terrain, kSimDt);
        BikeSimulator::Step(SBrake, InBrake, Cfg, Terrain, kSimDt);
    }

    // +Y pitch is nose-down, -Y pitch is nose-up
    MM_CHECK(SRev.AngularVel.Y < -0.05f);   // Panic rev pitches nose UP
    MM_CHECK(SBrake.AngularVel.Y > 0.05f);  // Brake tap pitches nose DOWN
}

MM_TEST("Gate1_AccelAndGearCurves_AllClasses") {
    auto RunAccel = [](EBikeClass Class, ESurfaceType Surf) {
        FSimConfig Cfg = MakeDefaultSimConfig(Class, EControlPreset::Pro);
        Cfg.Assists.bAutoClutch = true;
        Cfg.Assists.bAutoShift = true;
        FlatTerrain Terrain{};
        Terrain.Surface = Surf;
        FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
        FSimInput In{}; In.Throttle = 1.0f;
        for (int i = 0; i < 240 * 4; ++i) { // 4 seconds WOT
            BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
        }
        return S;
    };

    const FSimState Retro = RunAccel(EBikeClass::Retro2TScrambler, ESurfaceType::Tarmac);
    const FSimState B450 = RunAccel(EBikeClass::FourStroke450F, ESurfaceType::Tarmac);
    const FSimState B450Dirt = RunAccel(EBikeClass::FourStroke450F, ESurfaceType::DryLaterite);

    MM_CHECK((Retro.Flags & StateFlag::Bailed) == 0);
    MM_CHECK((B450.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(B450.LinearVel.X > Retro.LinearVel.X + 4.0f);  // 450F clearly faster than starter
    MM_CHECK(B450.LinearVel.X > 20.0f);                      // > 72 km/h in 4s
    MM_CHECK(B450.CurrentGear >= 2);
    MM_CHECK(B450Dirt.LinearVel.X > 16.0f);
}

MM_TEST("Gate2_HeavyLandingAndBumpStopNoPogo") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FlatTerrain Terrain{};
    FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 3.5f}, Quat::Identity(), Cfg);
    S.LinearVel = {22.0f, 0.0f, 0.0f};
    S.FrontWheel.SpinRate = 22.0f / Cfg.Bike.FrontSusp.WheelRadiusM;
    S.RearWheel.SpinRate = 22.0f / Cfg.Bike.RearSusp.WheelRadiusM;

    FSimInput In{};
    bool bTouched = false;
    bool bReboundedAirborne = false;
    ELandingGrade SeenGrade = ELandingGrade::None;

    for (int i = 0; i < 240 * 3; ++i) {
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
        if (Ev.LandingGrade != ELandingGrade::None) SeenGrade = Ev.LandingGrade;
        const bool Grounded = (S.FrontWheel.bGrounded != 0) || (S.RearWheel.bGrounded != 0);
        if (Grounded) bTouched = true;
        else if (bTouched) bReboundedAirborne = true;
    }

    MM_CHECK(bTouched);
    MM_CHECK(!bReboundedAirborne);
    MM_CHECK(SeenGrade == ELandingGrade::Perfect || SeenGrade == ELandingGrade::Good);
    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
}

MM_TEST("Gate3_PreloadPopIncreasesRampApex") {
    auto LaunchJump = [](bool bUsePreload) {
        FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
        Cfg.Assists.bAutoClutch = true;
        Cfg.Assists.bAutoShift = true;
        JumpRampTerrain Terrain{};
        FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 0.50f}, Quat::Identity(), Cfg);
        S.LinearVel = {18.0f, 0.0f, 0.0f};
        S.RearWheel.SpinRate = 18.0f / Cfg.Bike.RearSusp.WheelRadiusM;
        S.FrontWheel.SpinRate = 18.0f / Cfg.Bike.FrontSusp.WheelRadiusM;

        float MaxZ = 0.0f;
        for (int i = 0; i < 240 * 4; ++i) {
            FSimInput In{};
            In.Throttle = (S.Position.X < Terrain.RampEndX) ? 0.65f : 0.0f;
            if (bUsePreload) {
                if (S.Position.X >= 27.0f && S.Position.X < 33.5f) {
                    In.RiderX = -0.95f; // Crouch to charge preload on ramp face
                } else if (S.Position.X >= 33.5f && S.Position.X <= 35.2f) {
                    In.RiderX = 0.85f;
                    In.bPreloadFlickUp = 1; // Pop right at the lip
                }
            }
            BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
            if (S.Position.Z > MaxZ) MaxZ = S.Position.Z;
        }
        return MaxZ;
    };

    const float ApexNoPop = LaunchJump(false);
    const float ApexPop = LaunchJump(true);
    MM_CHECK(ApexNoPop > 3.5f);
    MM_CHECK(ApexPop > ApexNoPop * 1.12f);
}

MM_TEST("Gate4_BermDriftSmoothSlipNoNaN") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    Cfg.Assists.bAutoShift = true;
    FlatTerrain Terrain{};
    Terrain.Surface = ESurfaceType::DryLaterite;

    FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
    S.LinearVel = {14.0f, 0.0f, 0.0f};
    S.RearWheel.SpinRate = 14.0f / Cfg.Bike.RearSusp.WheelRadiusM;
    S.FrontWheel.SpinRate = 14.0f / Cfg.Bike.FrontSusp.WheelRadiusM;

    float MaxSlip = 0.0f;
    for (int i = 0; i < 240 * 3; ++i) {
        FSimInput In{};
        In.SteerLean = 0.65f; // Lean into sustained right turn
        In.Throttle = 0.85f;
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
        MaxSlip = std::max(MaxSlip, Ev.MaxWheelSlip);
        MM_CHECK(std::isfinite(S.Position.X) && std::isfinite(S.Position.Y) && std::isfinite(S.Position.Z));
    }

    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(MaxSlip > 0.05f);
    MM_CHECK(S.Position.Y < -4.0f); // Turned right (-Y)
}

MM_TEST("Gate5_SavuBaaviVerticalCylinderWallRide") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro, ETyreCompound::StreetStunt);
    Cfg.Assists.bAutoClutch = true;
    Cfg.Assists.bAutoShift = true;
    VerticalCylinderTerrain Barrel{};
    Barrel.RadiusM = 6.0f;

    // Start riding horizontally CCW along inner wall at (R - 0.50, 0, 4.0):
    // Forward = +Y, Up = -X (radially inward), Left = -Z (right-handed: Forward x Left = Up)
    // Quat rotating +X->+Y, +Y->-Z, +Z->-X: yaw +90 then roll -90
    const Quat QWall = (Quat::FromAxisAngle({0, 0, 1}, kPi * 0.5f) *
                        Quat::FromAxisAngle({1, 0, 0}, -kPi * 0.5f)).Normalized();
    FSimState S = BikeSimulator::MakeInitialState({Barrel.RadiusM - 0.50f, 0.0f, 4.0f}, QWall, Cfg);
    const float SpeedMs = 35.0f / 3.6f; // 35 km/h (~9.72 m/s > ~30 km/h critical speed)
    S.LinearVel = {0.0f, SpeedMs, 0.0f};
    S.RearWheel.SpinRate = SpeedMs / Cfg.Bike.RearSusp.WheelRadiusM;
    S.FrontWheel.SpinRate = SpeedMs / Cfg.Bike.FrontSusp.WheelRadiusM;

    float AccumulatedAngle = 0.0f;
    float PrevTheta = std::atan2(S.Position.Y, S.Position.X);
    int WallTicks = 0;

    for (int i = 0; i < 240 * 14; ++i) { // ~14 seconds (~3.5+ revolutions)
        FSimInput In{};
        const float CurSpeed = Length(S.LinearVel);
        In.Throttle = (CurSpeed < 12.5f) ? 0.65f : 0.25f;
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Barrel, kSimDt);
        if (Ev.bWallRideActive && (Ev.FrontNormalLoadN + Ev.RearNormalLoadN) > 500.0f) {
            ++WallTicks;
        }
        const float Theta = std::atan2(S.Position.Y, S.Position.X);
        float DTheta = Theta - PrevTheta;
        if (DTheta < -kPi) DTheta += kTwoPi;
        if (DTheta > kPi) DTheta -= kTwoPi;
        AccumulatedAngle += DTheta;
        PrevTheta = Theta;
    }

    MM_CHECK(AccumulatedAngle >= 3.0f * kTwoPi); // >= 3 full revolutions on vertical wood wall
    MM_CHECK(WallTicks > 240 * 10);
    MM_CHECK(S.Position.Z > 0.5f);               // Did not slide down to floor
}

MM_TEST("Gate6_TrickInertiaSpeedupAndUngrippedLandingBail") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
    FlatTerrain HighAir{}; HighAir.HeightZ = -500.0f;

    auto RunFlipRate = [&](uint16_t TrickId) {
        FSimState S = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), Cfg);
        FSimInput In{};
        In.RiderX = -1.0f; // Pitch nose up (backflip)
        In.RequestedTrickId = TrickId;
        In.bHoldTrick = (TrickId != 0) ? 1 : 0;
        for (int i = 0; i < 120; ++i) {
            BikeSimulator::Step(S, In, Cfg, HighAir, kSimDt);
        }
        return std::fabs(S.AngularVel.Y);
    };

    const float NeutralFlipRate = RunFlipRate(0);
    const float TuckedFlipRate = RunFlipRate(1); // BackflipTuck
    MM_CHECK(TuckedFlipRate > NeutralFlipRate * 1.15f);

    // Landing while holding Namaskara (hands off bars) must bail
    FlatTerrain Ground{};
    FSimState S = BikeSimulator::MakeInitialState({0, 0, 2.5f}, Quat::Identity(), Cfg);
    S.AirTime = 0.5f;
    S.LinearVel = {10.0f, 0.0f, -3.0f};
    FSimInput In{};
    In.RequestedTrickId = 3; // Namaskara
    In.bHoldTrick = 1;
    bool bBailed = false;
    for (int i = 0; i < 180; ++i) {
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Ground, kSimDt);
        if (Ev.bBailedThisStep) { bBailed = true; break; }
    }
    MM_CHECK(bBailed);
}

MM_TEST("Gate7_RollbackConsistency25Ticks") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    FlatTerrain Terrain{};

    FSimState Cont = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
    FRollbackBuffer<128> Buf{};

    for (int i = 0; i < 60; ++i) {
        FSimInput In{};
        In.Throttle = 0.8f;
        In.SteerLean = (i > 20) ? 0.4f : 0.0f;
        Buf.Push(Cont, In);
        BikeSimulator::Step(Cont, In, Cfg, Terrain, kSimDt);
    }

    FSimState Snap{};
    FSimInput DummyIn{};
    MM_CHECK(Buf.TryGet(Cont.Tick - 25, Snap, DummyIn));

    const FSimState Replayed = Buf.Reconcile(Snap, Cfg, Terrain, kSimDt);
    MM_CHECK(Length(Replayed.Position - Cont.Position) < 1e-4f);
    MM_CHECK(std::fabs(QuatDot(Replayed.Orientation, Cont.Orientation)) > 0.999999f);
}

MM_TEST("Gate8_MicrobenchmarkP99Under150Microseconds") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    FlatTerrain Terrain{};

    std::array<FSimState, 4> Bikes{};
    for (size_t i = 0; i < 4; ++i) {
        Bikes[i] = BikeSimulator::MakeInitialState({static_cast<float>(i) * 3.0f, 0.0f, 0.50f}, Quat::Identity(), Cfg);
    }
    FSimInput In{}; In.Throttle = 0.7f; In.SteerLean = 0.25f;

    constexpr int Steps = 10000;
    std::vector<double> SamplesUs;
    SamplesUs.reserve(Steps);

    for (int s = 0; s < Steps; ++s) {
        const auto T0 = std::chrono::steady_clock::now();
        for (auto& B : Bikes) {
            BikeSimulator::Step(B, In, Cfg, Terrain, kSimDt);
        }
        const auto T1 = std::chrono::steady_clock::now();
        const double UsPerBike = std::chrono::duration<double, std::micro>(T1 - T0).count() / 4.0;
        SamplesUs.push_back(UsPerBike);
    }

    std::sort(SamplesUs.begin(), SamplesUs.end());
    const double P99Us = SamplesUs[static_cast<size_t>(Steps * 0.99)];
    std::printf("  [PERF] MMBikeSimCore p99 = %.2f us / bike / step (budget <= 150.00 us)\n", P99Us);
    MM_CHECK(P99Us <= 150.0);
}
