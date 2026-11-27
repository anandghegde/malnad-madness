#include "TestHarness.h"
#include "SimConfig.h"
#include "TyreModel.h"
#include "Drivetrain.h"

using namespace mm::sim;

MM_TEST("Tyre_CamberThrustAndFrictionEllipse") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FWheelState Wheel{};
    Wheel.SpinRate = 10.0f / 0.33f; // Matching 10 m/s forward speed -> zero slip
    FGroundHit Hit{};
    Hit.bHit = true;
    Hit.Normal = {0.0f, 0.0f, 1.0f};
    Hit.Surface = ESurfaceType::DryLaterite;

    // Bike leaned 30 deg LEFT: Up tilts toward +Y (left)
    const Vec3 BikeUp = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, -30.0f * kDegToRad).Up();
    const FTyreForceResult CamberRes = SolveTyreForces(
        Cfg, Hit, {1.0f, 0.0f, 0.0f}, BikeUp, {10.0f, 0.0f, 0.0f}, 0.33f, 900.0f, Wheel, kSimDt);
    // Camber thrust must push LEFT (+Y) even at zero slip angle
    MM_CHECK(CamberRes.ForceWorld.Y > 150.0f);

    // Heavy spin + heavy lateral slip must stay bounded by combined friction ellipse
    Wheel.SpinRate = 80.0f;
    Wheel.SlipLongFiltered = 0.5f;
    Wheel.SlipLatFiltered = 0.5f;
    const FTyreForceResult Combined = SolveTyreForces(
        Cfg, Hit, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {10.0f, -6.0f, 0.0f}, 0.33f, 900.0f, Wheel, kSimDt);
    const float MaxF = 900.0f * Cfg.Surface(ESurfaceType::DryLaterite).DryMuLong * 1.15f;
    MM_CHECK(Length({Combined.ForceWorld.X, Combined.ForceWorld.Y, 0.0f}) <= MaxF);
}

MM_TEST("Tyre_WetnessReducesGripAndMudPaddleBeatsHardPackInMud") {
    const FSimConfig DryCfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro, ETyreCompound::HardPack);
    const FSimConfig MudCfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro, ETyreCompound::SoftMudPaddle);

    FGroundHit DryLat{}; DryLat.bHit = true; DryLat.Surface = ESurfaceType::DryLaterite; DryLat.Wetness = 0.0f;
    FGroundHit WetLat = DryLat; WetLat.Wetness = 1.0f;
    FGroundHit Mud{}; Mud.bHit = true; Mud.Surface = ESurfaceType::MudDeep; Mud.Wetness = 0.8f;

    FWheelState W1{}; W1.SpinRate = 45.0f; W1.SlipLongFiltered = 0.16f;
    FWheelState W2 = W1;
    const auto RDry = SolveTyreForces(DryCfg, DryLat, {1, 0, 0}, {0, 0, 1}, {10, 0, 0}, 0.33f, 900.0f, W1, kSimDt);
    const auto RWet = SolveTyreForces(DryCfg, WetLat, {1, 0, 0}, {0, 0, 1}, {10, 0, 0}, 0.33f, 900.0f, W2, kSimDt);
    MM_CHECK(RDry.ForceWorld.X > RWet.ForceWorld.X * 1.3f);

    FWheelState W3 = W1, W4 = W1;
    const auto RMudHard = SolveTyreForces(DryCfg, Mud, {1, 0, 0}, {0, 0, 1}, {8, 0, 0}, 0.33f, 900.0f, W3, kSimDt);
    const auto RMudSoft = SolveTyreForces(MudCfg, Mud, {1, 0, 0}, {0, 0, 1}, {8, 0, 0}, 0.33f, 900.0f, W4, kSimDt);
    MM_CHECK(RMudSoft.ForceWorld.X > RMudHard.ForceWorld.X * 1.3f);
}

MM_TEST("Drivetrain_TwoStrokePowerbandVsFourStrokeAndClutchPop") {
    const FSimConfig C2T = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    const FSimConfig C4T = MakeDefaultSimConfig(EBikeClass::FourStroke450F, EControlPreset::Pro);

    const float T2Low = SampleEngineTorqueNm(C2T.Bike, 3200.0f, 1.0f);
    const float T2High = SampleEngineTorqueNm(C2T.Bike, 7500.0f, 1.0f);
    const float T4Low = SampleEngineTorqueNm(C4T.Bike, 3200.0f, 1.0f);
    // 2T has sharper low-to-high powerband ratio than 4T
    MM_CHECK((T2High / T2Low) > (C4T.Bike.TorqueCurveNm[7] / T4Low));

    // Clutch pop delivers strong positive rear wheel torque when engine revs high
    FSimState S{};
    S.EngineRPM = 8000.0f;
    S.CurrentGear = 1;
    S.RearWheel.SpinRate = 5.0f;
    FSimInput In{};
    In.Throttle = 1.0f;
    In.Clutch = 0.0f; // Engaged
    const FDrivetrainResult Res = StepDrivetrain(C2T, S, In, 0.0f, kSimDt);
    MM_CHECK(Res.RearDriveTorqueNm > 400.0f);
}
