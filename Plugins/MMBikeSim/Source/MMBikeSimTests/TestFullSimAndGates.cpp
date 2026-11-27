#include "TestHarness.h"
#include "TestTerrains.h"
#include "BikeSimulator.h"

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
