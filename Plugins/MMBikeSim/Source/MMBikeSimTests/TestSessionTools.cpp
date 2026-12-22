#include "TestHarness.h"
#include "TestTerrains.h"
#include "SessionTools.h"
#include <cmath>
#include <cstring>

using namespace mm::sim;
using namespace mm::test;

MM_TEST("SessionTools_MarkerDropWarpAndLineCodeRoundTrip") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::Retro2TScrambler, EControlPreset::Pro);

    FSimState S = BikeSimulator::MakeInitialState({412.0f, -835.0f, 24.0f},
                                                  Quat::FromAxisAngle({0, 0, 1}, 1.25f), Cfg);
    S.LinearVel = {14.0f, 3.0f, -5.0f};
    S.Flags |= StateFlag::Bailed;

    const FSessionMarker Marker = DropSessionMarker(S);
    MM_CHECK(Marker.bValid);
    MM_CHECK_NEAR(Marker.Position.X, 412.0f, 1e-3f);
    MM_CHECK_NEAR(Marker.YawRad, 1.25f, 1e-3f);

    const FSimState Warped = WarpToSessionMarker(Marker, Cfg, 0.50f);
    MM_CHECK((Warped.Flags & StateFlag::Bailed) == 0);
    MM_CHECK_NEAR(Length(Warped.LinearVel), 0.0f, 1e-5f);
    MM_CHECK_NEAR(Warped.Position.X, 412.0f, 1e-3f);
    MM_CHECK_NEAR(Warped.Position.Z, 24.50f, 1e-3f);
    MM_CHECK_NEAR(Warped.EngineRPM, Cfg.Bike.IdleRPM, 1e-3f);

    // 6-character Line Code encode / decode round-trip & corruption rejection
    char Code[7]{};
    MM_CHECK(EncodeLineCode(Marker, Code));
    MM_CHECK(std::strlen(Code) == 6);

    FSessionMarker Decoded{};
    MM_CHECK(DecodeLineCode(Code, Decoded));
    MM_CHECK(Decoded.bValid);
    MM_CHECK(std::fabs(Decoded.Position.X - Marker.Position.X) < 4.5f); // 4 km / 1023 ~ 3.9m grid
    MM_CHECK(std::fabs(Decoded.Position.Y - Marker.Position.Y) < 4.5f);
    MM_CHECK(std::fabs(Decoded.YawRad - Marker.YawRad) < 0.12f);

    // Flipping one character must fail checksum validation
    char Corrupted[7]{};
    std::memcpy(Corrupted, Code, 7);
    Corrupted[0] = (Corrupted[0] == 'A') ? 'B' : 'A';
    FSessionMarker BadMarker{};
    MM_CHECK(!DecodeLineCode(Corrupted, BadMarker));
    MM_CHECK(!DecodeLineCode("SHORT", BadMarker));
}

MM_TEST("SessionTools_RewindBuffer15SecondsAndGhostTrack") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    Cfg.Assists.bAutoShift = true;
    FlatTerrain Terrain{};

    FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
    FRewindBuffer<450> Rewind{};
    FGhostTrack Ghost{};

    FSimInput In{};
    In.Throttle = 0.75f;
    float PosAt12s = 0.0f;

    // Simulate 16 seconds (tests ring wrap past 450 snapshots at 30 Hz)
    for (int i = 0; i < 240 * 16; ++i) {
        const float T = static_cast<float>(i) * kSimDt;
        Rewind.Record(S);
        Ghost.RecordSample(T, S);
        if (i == 240 * 12) {
            PosAt12s = S.Position.X;
        }
        BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
    }

    MM_CHECK(Rewind.Count() == 450);
    MM_CHECK(Rewind.StoredDurationSec() > 14.9f);

    // Rewind 4 seconds back (from t=16s -> t=12s) and verify resuming sim continues recording cleanly
    FSimState Rewound{};
    MM_CHECK(Rewind.RewindBySeconds(4.0f, Rewound));
    MM_CHECK(std::fabs(Rewound.Position.X - PosAt12s) < 1.5f);
    const size_t CountAfterRewind = Rewind.Count();
    MM_CHECK(CountAfterRewind < 450);

    for (int i = 0; i < 40; ++i) {
        BikeSimulator::Step(Rewound, In, Cfg, Terrain, kSimDt);
        Rewind.Record(Rewound);
    }
    MM_CHECK(Rewind.Count() > CountAfterRewind);

    // Ghost interpolation check at midpoint t=12.0s
    FGhostSample GSample{};
    MM_CHECK(Ghost.SampleAtTime(12.0f, GSample));
    MM_CHECK(std::fabs(GSample.Position.X - PosAt12s) < 1.0f);
}

MM_TEST("SessionTools_GarageUpgradesMeasurablyChangePhysics") {
    const FBikePhysicsConfig StockBike = MakeBikePreset(EBikeClass::TwoStroke250);
    FBikeUpgradeLoadout Loadout{};
    Loadout.EngineStage = 2;
    Loadout.bTitaniumSubframe = true;
    Loadout.bFMXSeatCutouts = true;
    Loadout.bFreestyleShockValving = true;
    Loadout.bStuntHandBrakeKit = true;
    Loadout.FrontSprocketTeeth = 12;
    Loadout.RearSprocketTeeth = 52;
    Loadout.RearCompClicks = 16;

    const FBikePhysicsConfig UpgradedBike = BakeUpgradedBikeConfig(StockBike, Loadout);
    MM_CHECK_NEAR(UpgradedBike.DryMassKg, StockBike.DryMassKg - 5.0f, 1e-3f);
    MM_CHECK(UpgradedBike.ChassisInertia.Y < StockBike.ChassisInertia.Y);
    MM_CHECK(UpgradedBike.TrickRecoveryScale > StockBike.TrickRecoveryScale * 1.14f);
    MM_CHECK(UpgradedBike.PreloadPopBonusScale > StockBike.PreloadPopBonusScale * 1.11f);
    MM_CHECK(UpgradedBike.FrontBrakeMaxNm > StockBike.FrontBrakeMaxNm * 1.19f);
    MM_CHECK_NEAR(UpgradedBike.FinalDriveRatio, 52.0f / 12.0f, 1e-3f);
    MM_CHECK(UpgradedBike.RearSusp.CompClicks == 16);

    // Verify Titanium Subframe + lower inertia produces faster mid-air flip rotation
    FSimConfig StockCfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    FSimConfig UpCfg = StockCfg;
    UpCfg.Bike = UpgradedBike;

    FlatTerrain HighAir{}; HighAir.HeightZ = -500.0f;
    FSimState SStock = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), StockCfg);
    FSimState SUp = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), UpCfg);
    FSimInput In{}; In.RiderX = -1.0f;

    for (int i = 0; i < 120; ++i) {
        BikeSimulator::Step(SStock, In, StockCfg, HighAir, kSimDt);
        BikeSimulator::Step(SUp, In, UpCfg, HighAir, kSimDt);
    }
    MM_CHECK(std::fabs(SUp.AngularVel.Y) > std::fabs(SStock.AngularVel.Y) * 1.05f);
}
