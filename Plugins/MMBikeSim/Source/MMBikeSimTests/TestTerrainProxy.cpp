#include "TestHarness.h"
#include "BikeSimulator.h"
#include "TerrainProxy.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

using namespace mm::sim;

MM_TEST("TerrainProxy_HeightfieldSlopeAndSurfaceSampling") {
    FCachedTerrainProxy Proxy{};
    // 24m x 24m patch centered at origin, 0.5m cells (49x49 verts)
    Proxy.Heightfield.Init(-12.0f, -12.0f, 0.5f, 49, 49, ESurfaceType::DryLaterite, 0.25f);
    for (int32_t y = 0; y < 49; ++y) {
        for (int32_t x = 0; x < 49; ++x) {
            const float WorldX = -12.0f + static_cast<float>(x) * 0.5f;
            Proxy.Heightfield.SetHeight(x, y, 0.20f * WorldX); // 0.20 grade rising along +X
        }
    }
    Proxy.Heightfield.SetCellSurface(26, 24, ESurfaceType::MudDeep, 0.90f);

    // Ray straight down at X = 1.25, Y = 0.25 (inside cell (26, 24))
    const FGroundHit Hit = Proxy.ProbeWheelRay({1.25f, 0.25f, 2.0f}, {1.25f, 0.25f, -1.0f}, 0.33f);
    MM_CHECK(Hit.bHit);
    MM_CHECK_NEAR(Hit.Position.Z, 0.25f, 1e-3f);
    MM_CHECK(Hit.Surface == ESurfaceType::MudDeep);
    MM_CHECK_NEAR(Hit.Wetness, 0.90f, 1e-4f);

    // Expected normal for z = 0.2x is normalize(-0.2, 0, 1)
    const Vec3 ExpN = Normalize({-0.2f, 0.0f, 1.0f});
    MM_CHECK_NEAR(Hit.Normal.X, ExpN.X, 1e-3f);
    MM_CHECK_NEAR(Hit.Normal.Z, ExpN.Z, 1e-3f);
}

MM_TEST("TerrainProxy_BVHRampAndMovingBusSurfaceVelocity") {
    FCachedTerrainProxy Proxy{};
    Proxy.Heightfield.Init(-20.0f, -20.0f, 1.0f, 41, 41, ESurfaceType::Tarmac, 0.0f);

    // Moving Ghat bus roof (2.5m high) sliding at +12 m/s along +X + wooden kicker ramp
    std::vector<FStuntTriangle> Tris;
    FLocalStuntBVH::AppendQuad(
        Tris,
        {0.0f, -1.5f, 2.5f}, {10.0f, -1.5f, 2.5f},
        {10.0f, 1.5f, 2.5f}, {0.0f, 1.5f, 2.5f},
        ESurfaceType::Wood, 0.0f, {12.0f, 0.0f, 0.0f});
    FLocalStuntBVH::AppendRamp(Tris, -12.0f, -4.0f, 0.0f, 2.0f, 0.0f, 2.0f, ESurfaceType::MangaloreTile);
    Proxy.StuntBVH.Build(std::move(Tris));

    // Ray above bus roof hits roof (Z=2.5) instead of heightfield (Z=0) and reports moving velocity
    const FGroundHit BusHit = Proxy.ProbeWheelRay({5.0f, 0.0f, 3.2f}, {5.0f, 0.0f, -0.5f}, 0.33f);
    MM_CHECK(BusHit.bHit);
    MM_CHECK_NEAR(BusHit.Position.Z, 2.5f, 1e-3f);
    MM_CHECK_NEAR(BusHit.SurfaceVelocity.X, 12.0f, 1e-4f);
    MM_CHECK(BusHit.Surface == ESurfaceType::Wood);

    // Ray above ramp hits sloped MangaloreTile ramp
    const FGroundHit RampHit = Proxy.ProbeWheelRay({-8.0f, 0.0f, 3.0f}, {-8.0f, 0.0f, -0.5f}, 0.33f);
    MM_CHECK(RampHit.bHit);
    MM_CHECK_NEAR(RampHit.Position.Z, 1.0f, 1e-3f);
    MM_CHECK(RampHit.Surface == ESurfaceType::MangaloreTile);
}

MM_TEST("TerrainProxy_RutGridCarvingAndLateralCentering") {
    FCachedTerrainProxy Proxy{};
    Proxy.Heightfield.Init(-12.0f, -12.0f, 0.5f, 49, 49, ESurfaceType::Loam, 0.3f);
    Proxy.RutGrid.Init(-12.0f, -12.0f, 0.10f, 240, 240, 0.18f);

    // Carve a deep rut line along Y = 0 from X = -5 to +5
    for (float x = -5.0f; x <= 5.0f; x += 0.05f) {
        Proxy.RutGrid.CarveRut({x, 0.0f, 0.0f}, 0.25f, 0.03f);
    }

    // Center of rut is depressed below base heightfield (Z < 0)
    const FGroundHit CenterHit = Proxy.ProbeWheelRay({0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -0.5f}, 0.33f);
    MM_CHECK(CenterHit.bHit);
    MM_CHECK(CenterHit.RutDepth > 0.05f);
    MM_CHECK(CenterHit.Position.Z < -0.05f);

    // Offset slightly left (+Y = +0.12m): RutGradWorld.Y should be positive (uphill to left),
    // which pushes wheel right (-Y) back toward the trough center in TyreModel.
    const FGroundHit LeftWallHit = Proxy.ProbeWheelRay({0.0f, 0.12f, 1.0f}, {0.0f, 0.12f, -0.5f}, 0.33f);
    MM_CHECK(LeftWallHit.bHit);
    MM_CHECK(LeftWallHit.RutGradWorld.Y > 0.05f);

    // Sim-driven carving: Loam carves ruts while Tarmac does not
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    Proxy.RutGrid.Clear();
    FSimState S = BikeSimulator::MakeInitialState({-4.0f, 2.0f, 0.50f}, Quat::Identity(), Cfg);
    S.LinearVel = {10.0f, 0.0f, 0.0f};
    FSimInput In{}; In.Throttle = 0.7f;
    for (int i = 0; i < 60; ++i) {
        BikeSimulator::Step(S, In, Cfg, Proxy, kSimDt);
        Proxy.RutGrid.CarveFromSimState(S, Cfg, kSimDt);
    }
    float CarvedDepth = 0.0f;
    Vec3 Grad{};
    MM_CHECK(Proxy.RutGrid.SampleRut(S.Position.X - 0.7f, 2.0f, CarvedDepth, Grad));
    MM_CHECK(CarvedDepth > 0.001f);

    // Tarmac has RutRate == 0 -> never carves
    Proxy.Heightfield.Init(-12.0f, -12.0f, 0.5f, 49, 49, ESurfaceType::Tarmac, 0.0f);
    Proxy.RutGrid.Clear();
    S = BikeSimulator::MakeInitialState({-4.0f, 2.0f, 0.50f}, Quat::Identity(), Cfg);
    S.LinearVel = {10.0f, 0.0f, 0.0f};
    for (int i = 0; i < 60; ++i) {
        BikeSimulator::Step(S, In, Cfg, Proxy, kSimDt);
        Proxy.RutGrid.CarveFromSimState(S, Cfg, kSimDt);
    }
    Proxy.RutGrid.SampleRut(S.Position.X - 0.7f, 2.0f, CarvedDepth, Grad);
    MM_CHECK_NEAR(CarvedDepth, 0.0f, 1e-6f);
}

MM_TEST("TerrainProxy_BVHSavuBaaviAndSahyadriWall") {
    FCachedTerrainProxy Proxy{};
    std::vector<FStuntTriangle> BarrelTris;
    FLocalStuntBVH::AppendInnerCylinder(BarrelTris, {0.0f, 0.0f, 0.0f}, 6.0f, 10.0f, 64, ESurfaceType::Wood);
    Proxy.StuntBVH.Build(std::move(BarrelTris));

    // Ray pointing radially outward (+X) hits inner cylinder wall with inward normal (-X)
    const FGroundHit WallHit = Proxy.ProbeWheelRay({5.3f, 0.0f, 4.0f}, {6.4f, 0.0f, 4.0f}, 0.33f);
    MM_CHECK(WallHit.bHit);
    MM_CHECK_NEAR(WallHit.Position.X, 6.0f, 0.05f);
    MM_CHECK(WallHit.Normal.X < -0.98f);

    // Ride a full revolution inside the triangulated BVH Savu Baavi barrel without facet snagging
    FSimConfig BarrelCfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro, ETyreCompound::StreetStunt);
    BarrelCfg.Assists.bAutoClutch = true;
    BarrelCfg.Assists.bAutoShift = true;
    const Quat QWall = (Quat::FromAxisAngle({0, 0, 1}, kPi * 0.5f) *
                        Quat::FromAxisAngle({1, 0, 0}, -kPi * 0.5f)).Normalized();
    FSimState B = BikeSimulator::MakeInitialState({5.50f, 0.0f, 4.0f}, QWall, BarrelCfg);
    const float SpeedMs = 36.0f / 3.6f;
    B.LinearVel = {0.0f, SpeedMs, 0.0f};
    B.RearWheel.SpinRate = SpeedMs / BarrelCfg.Bike.RearSusp.WheelRadiusM;
    B.FrontWheel.SpinRate = SpeedMs / BarrelCfg.Bike.FrontSusp.WheelRadiusM;
    float AccAngle = 0.0f;
    float PrevTheta = std::atan2(B.Position.Y, B.Position.X);
    for (int i = 0; i < 240 * 5; ++i) {
        FSimInput In{};
        In.Throttle = (Length(B.LinearVel) < 12.0f) ? 0.65f : 0.25f;
        BikeSimulator::Step(B, In, BarrelCfg, Proxy, kSimDt);
        const float Theta = std::atan2(B.Position.Y, B.Position.X);
        float DTheta = Theta - PrevTheta;
        if (DTheta < -kPi) DTheta += kTwoPi;
        if (DTheta > kPi) DTheta -= kTwoPi;
        AccAngle += DTheta;
        PrevTheta = Theta;
    }
    MM_CHECK(AccAngle >= kTwoPi);
    MM_CHECK(B.Position.Z > 1.0f);

    // Sahyadri perimeter launches bike inward & upward when crossing outer boundary
    Proxy.SahyadriWall.bEnabled = true;
    Proxy.SahyadriWall.OuterRadiusM = 500.0f;
    Proxy.SahyadriWall.LaunchInwardSpeedMs = 42.0f;
    Proxy.SahyadriWall.LaunchUpwardSpeedMs = 26.0f;

    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::Retro2TScrambler, EControlPreset::Pro);
    FSimState S = BikeSimulator::MakeInitialState({505.0f, 0.0f, 5.0f}, Quat::Identity(), Cfg);
    const auto Ev = BikeSimulator::Step(S, FSimInput{}, Cfg, Proxy, kSimDt);
    MM_CHECK(Ev.bSahyadriLaunched);
    MM_CHECK(Ev.bBailedThisStep);
    MM_CHECK(S.LinearVel.X < -35.0f);
    MM_CHECK(S.LinearVel.Z > 20.0f);
}

MM_TEST("TerrainProxy_RealProxyP99Under150Microseconds") {
    // Full ADR-03 cached terrain proxy: 24m x 24m heightfield (49x49) + 10cm RutGrid + 256-tri Local BVH
    // Place stunt triangles across the exact area the 4 bikes ride so every ray traverses BVH leaves!
    FCachedTerrainProxy Proxy{};
    Proxy.Heightfield.Init(-12.0f, -12.0f, 0.5f, 49, 49, ESurfaceType::DryLaterite, 0.2f);
    for (int32_t y = 0; y < 49; ++y) {
        for (int32_t x = 0; x < 49; ++x) {
            const float H = 0.15f * std::sin(static_cast<float>(x) * 0.25f) * std::cos(static_cast<float>(y) * 0.25f);
            Proxy.Heightfield.SetHeight(x, y, H);
        }
    }
    Proxy.RutGrid.Init(-12.0f, -12.0f, 0.10f, 240, 240, 0.18f);
    for (float x = -10.0f; x <= 10.0f; x += 0.2f) {
        Proxy.RutGrid.CarveRut({x, 0.0f, 0.0f}, 0.18f, 0.06f);
    }

    // Build 256 triangles covering [-10..+10] x [-10..+10] (overlapping active wheel probe bounds)
    std::vector<FStuntTriangle> StuntTris;
    StuntTris.reserve(256);
    for (int i = 0; i < 128; ++i) {
        const float Ox = -10.0f + static_cast<float>(i % 16) * 1.25f;
        const float Oy = -10.0f + static_cast<float>(i / 16) * 2.5f;
        FLocalStuntBVH::AppendRamp(StuntTris, Ox, Ox + 1.1f, Oy, 0.8f, -0.05f, 0.12f, ESurfaceType::Wood);
    }
    Proxy.StuntBVH.Build(std::move(StuntTris));
    MM_CHECK(Proxy.StuntBVH.GetTriangleCount() == 256);

    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;

    std::array<FSimState, 4> Bikes{};
    for (size_t i = 0; i < 4; ++i) {
        Bikes[i] = BikeSimulator::MakeInitialState({-4.0f + static_cast<float>(i) * 1.5f, -3.0f + static_cast<float>(i) * 1.5f, 0.55f}, Quat::Identity(), Cfg);
    }
    FSimInput In{};
    In.Throttle = 0.55f;
    In.SteerLean = 0.35f;

    constexpr int Steps = 10000;
    std::vector<double> SamplesUs;
    SamplesUs.reserve(Steps);

    for (int s = 0; s < Steps; ++s) {
        // Keep bikes inside the 24m x 24m local tile just as MMTerrainProxyCache recenter would
        for (auto& B : Bikes) {
            if (std::fabs(B.Position.X) > 9.0f || std::fabs(B.Position.Y) > 9.0f) {
                B.Position.X = 0.0f;
                B.Position.Y = 0.0f;
            }
        }
        const auto T0 = std::chrono::steady_clock::now();
        for (auto& B : Bikes) {
            BikeSimulator::Step(B, In, Cfg, Proxy, kSimDt);
        }
        const auto T1 = std::chrono::steady_clock::now();
        SamplesUs.push_back(std::chrono::duration<double, std::micro>(T1 - T0).count() / 4.0);
    }

    std::sort(SamplesUs.begin(), SamplesUs.end());
    const double P99Us = SamplesUs[static_cast<size_t>(Steps * 0.99)];
    std::printf("  [PERF] Real Heightfield+RutGrid+256TriBVH p99 = %.2f us / bike / step (budget <= 150.00 us)\n", P99Us);
    MM_CHECK(P99Us <= 150.0);
}
