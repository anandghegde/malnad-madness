#include "SimConfig.h"
#include <cmath>

namespace mm::sim {

static std::array<FSurfaceConfig, static_cast<size_t>(ESurfaceType::Count)> MakeMalnadSurfaces() {
    std::array<FSurfaceConfig, static_cast<size_t>(ESurfaceType::Count)> S{};
    auto Set = [&](ESurfaceType T, float MuX, float MuY, float Wet, float Drag, float Sink, float Rut) {
        S[static_cast<size_t>(T)] = {MuX, MuY, Wet, Drag, Sink, Rut};
    };
    Set(ESurfaceType::DryLaterite,     0.92f, 0.88f, 0.62f, 0.030f, 0.01f, 0.25f);
    Set(ESurfaceType::WetLaterite,     0.60f, 0.56f, 0.85f, 0.055f, 0.04f, 0.85f);
    Set(ESurfaceType::Loam,            1.05f, 1.00f, 0.82f, 0.045f, 0.05f, 1.00f);
    Set(ESurfaceType::Sand,            0.78f, 0.72f, 1.05f, 0.085f, 0.07f, 0.95f);
    Set(ESurfaceType::MudDeep,         0.48f, 0.42f, 0.78f, 0.130f, 0.11f, 1.00f);
    Set(ESurfaceType::Gravel,          0.75f, 0.68f, 0.88f, 0.040f, 0.02f, 0.30f);
    Set(ESurfaceType::RockDry,         1.02f, 0.98f, 0.45f, 0.018f, 0.00f, 0.00f);
    Set(ESurfaceType::Grass,           0.80f, 0.76f, 0.65f, 0.035f, 0.01f, 0.20f);
    Set(ESurfaceType::Tarmac,          1.18f, 1.15f, 0.78f, 0.014f, 0.00f, 0.00f);
    Set(ESurfaceType::Wood,            0.88f, 0.85f, 0.58f, 0.020f, 0.00f, 0.00f);
    Set(ESurfaceType::ShallowWater,    0.62f, 0.58f, 1.00f, 0.095f, 0.03f, 0.00f);
    Set(ESurfaceType::FloodedSpillway, 0.52f, 0.46f, 1.00f, 0.015f, 0.00f, 0.00f);
    Set(ESurfaceType::MangaloreTile,   0.82f, 0.75f, 0.60f, 0.024f, 0.00f, 0.00f);
    return S;
}

static std::array<float, 16> MakeTorqueCurve(float PeakNm, bool bTwoStroke) {
    // Normalized curve shape from Idle to Redline (16 evenly spaced RPM bins)
    static constexpr std::array<float, 16> Shape2T = {
        0.28f, 0.30f, 0.34f, 0.40f, 0.48f, 0.58f, 0.72f, 0.88f,
        0.98f, 1.00f, 0.97f, 0.90f, 0.78f, 0.62f, 0.44f, 0.20f
    };
    static constexpr std::array<float, 16> Shape4T = {
        0.58f, 0.68f, 0.76f, 0.84f, 0.90f, 0.95f, 0.98f, 1.00f,
        0.99f, 0.96f, 0.91f, 0.85f, 0.78f, 0.70f, 0.58f, 0.35f
    };
    std::array<float, 16> Out{};
    const auto& S = bTwoStroke ? Shape2T : Shape4T;
    for (size_t i = 0; i < 16; ++i) Out[i] = PeakNm * S[i];
    return Out;
}

FBikePhysicsConfig MakeBikePreset(EBikeClass Class) {
    FBikePhysicsConfig B{};
    B.BikeClass = Class;
    B.FrontSusp.MountLocal = {0.74f, 0.0f, 0.05f};
    B.FrontSusp.RakeRad = 27.0f * kDegToRad;
    B.FrontSusp.WheelRadiusM = 0.34f;
    B.FrontSusp.SpringRateNPerM = 14500.0f;
    B.FrontSusp.CompDampLowNsPerM = 1350.0f;
    B.FrontSusp.CompDampHighNsPerM = 2800.0f;
    B.FrontSusp.ReboundDampNsPerM = 2200.0f;

    B.RearSusp.MountLocal = {-0.74f, 0.0f, 0.05f};
    B.RearSusp.RakeRad = 0.0f;
    B.RearSusp.WheelRadiusM = 0.33f;
    B.RearSusp.SpringRateNPerM = 17500.0f;
    B.RearSusp.CompDampLowNsPerM = 1600.0f;
    B.RearSusp.CompDampHighNsPerM = 3300.0f;
    B.RearSusp.ReboundDampNsPerM = 2700.0f;

    switch (Class) {
        case EBikeClass::Retro2TScrambler:
            B.DryMassKg = 122.0f;
            B.ChassisInertia = {23.0f, 46.0f, 40.0f};
            B.WheelbaseM = 1.38f;
            B.FrontSusp.MountLocal.X = 0.69f;
            B.RearSusp.MountLocal.X = -0.69f;
            B.FrontSusp.MaxTravelM = 0.20f;
            B.RearSusp.MaxTravelM = 0.19f;
            B.RedlineRPM = 9500.0f;
            B.EngineBrakingScale = 0.25f;
            B.EngineInertiaKgM2 = 0.016f;
            B.TorqueCurveNm = MakeTorqueCurve(22.0f, true);
            B.TrickRecoveryScale = 0.90f;
            break;
        case EBikeClass::TwoStroke125:
            B.DryMassKg = 94.0f;
            B.ChassisInertia = {17.0f, 35.0f, 30.0f};
            B.WheelbaseM = 1.46f;
            B.FrontSusp.MountLocal.X = 0.73f;
            B.RearSusp.MountLocal.X = -0.73f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 12800.0f;
            B.EngineBrakingScale = 0.20f;
            B.EngineInertiaKgM2 = 0.011f;
            B.TorqueCurveNm = MakeTorqueCurve(26.0f, true);
            B.NumGears = 6;
            B.TrickRecoveryScale = 1.12f;
            break;
        case EBikeClass::TwoStroke250:
            B.DryMassKg = 103.0f;
            B.ChassisInertia = {19.0f, 39.0f, 33.0f};
            B.WheelbaseM = 1.48f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 10500.0f;
            B.EngineBrakingScale = 0.25f;
            B.EngineInertiaKgM2 = 0.013f;
            B.TorqueCurveNm = MakeTorqueCurve(44.0f, true);
            B.TrickRecoveryScale = 1.05f;
            break;
        case EBikeClass::FourStroke250F:
            B.DryMassKg = 105.0f;
            B.ChassisInertia = {20.0f, 41.0f, 35.0f};
            B.WheelbaseM = 1.48f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 13800.0f;
            B.EngineBrakingScale = 0.85f;
            B.EngineInertiaKgM2 = 0.018f;
            B.TorqueCurveNm = MakeTorqueCurve(30.0f, false);
            B.TrickRecoveryScale = 1.00f;
            break;
        case EBikeClass::FourStroke450F:
            B.DryMassKg = 112.0f;
            B.ChassisInertia = {22.0f, 45.0f, 38.0f};
            B.WheelbaseM = 1.49f;
            B.FrontSusp.MountLocal.X = 0.745f;
            B.RearSusp.MountLocal.X = -0.745f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 11500.0f;
            B.EngineBrakingScale = 1.00f;
            B.EngineInertiaKgM2 = 0.022f;
            B.TorqueCurveNm = MakeTorqueCurve(51.0f, false);
            B.TrickRecoveryScale = 0.94f;
            break;
        case EBikeClass::FreestyleSpec:
        default:
            B.DryMassKg = 98.0f;
            B.ChassisInertia = {17.0f, 34.0f, 29.0f};
            B.WheelbaseM = 1.46f;
            B.FrontSusp.MountLocal.X = 0.73f;
            B.RearSusp.MountLocal.X = -0.73f;
            B.FrontSusp.MaxTravelM = 0.31f;
            B.RearSusp.MaxTravelM = 0.32f;
            B.RearSusp.FreestyleReboundPopBonus = 0.12f;
            B.RedlineRPM = 10800.0f;
            B.EngineBrakingScale = 0.30f;
            B.EngineInertiaKgM2 = 0.013f;
            B.TorqueCurveNm = MakeTorqueCurve(45.0f, true);
            B.TrickRecoveryScale = 1.25f;
            B.PreloadPopBonusScale = 1.15f;
            break;
    }
    return B;
}

FTyreCompoundConfig MakeTyreCompoundPreset(ETyreCompound Compound) {
    FTyreCompoundConfig T{};
    T.MuScale.fill(1.0f);
    T.DragScale.fill(1.0f);
    switch (Compound) {
        case ETyreCompound::HardPack:
            T.MuScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 1.08f;
            T.MuScale[static_cast<size_t>(ESurfaceType::DryLaterite)] = 1.06f;
            T.MuScale[static_cast<size_t>(ESurfaceType::MudDeep)] = 0.78f;
            break;
        case ETyreCompound::SoftMudPaddle:
            T.MuScale[static_cast<size_t>(ESurfaceType::MudDeep)] = 1.32f;
            T.MuScale[static_cast<size_t>(ESurfaceType::WetLaterite)] = 1.20f;
            T.MuScale[static_cast<size_t>(ESurfaceType::Sand)] = 1.18f;
            T.MuScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 0.82f;
            T.DragScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 1.25f;
            break;
        case ETyreCompound::StreetStunt:
            T.MuScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 1.16f;
            T.MuScale[static_cast<size_t>(ESurfaceType::Wood)] = 1.12f;
            T.MuScale[static_cast<size_t>(ESurfaceType::MangaloreTile)] = 1.10f;
            T.MuScale[static_cast<size_t>(ESurfaceType::MudDeep)] = 0.65f;
            break;
        case ETyreCompound::Intermediate:
        default:
            break;
    }
    return T;
}

FAssistConfig MakeAssistPreset(EControlPreset Preset) {
    FAssistConfig A{};
    if (Preset == EControlPreset::Arcade) {
        A.bOneStickRider = true;
        A.bAutoClutch = true;
        A.bAutoShift = true;
        A.bArcadePreloadButton = true;
        A.StabilityAssist = 0.80f;
        A.TractionControl = 0.70f;
        A.LandingAssist = 0.60f;
        A.WheelieBandDeg = 10.0f;
    } else {
        A.bOneStickRider = false;
        A.bAutoClutch = false;
        A.bAutoShift = false;
        A.bArcadePreloadButton = false;
        A.StabilityAssist = 0.10f;
        A.TractionControl = 0.0f;
        A.LandingAssist = 0.0f;
        A.WheelieBandDeg = 4.0f;
    }
    return A;
}

FSimConfig MakeDefaultSimConfig(EBikeClass BikeClass, EControlPreset ControlPreset, ETyreCompound Compound) {
    FSimConfig Cfg{};
    Cfg.Bike = MakeBikePreset(BikeClass);
    Cfg.Tyre = MakeTyreCompoundPreset(Compound);
    Cfg.Assists = MakeAssistPreset(ControlPreset);
    Cfg.Surfaces = MakeMalnadSurfaces();
    Cfg.NumTricks = 5;
    Cfg.Tricks[0] = {1, "BackflipTuck", {0.0f, 0.0f, -0.18f}, {0.82f, 0.72f, 0.85f}, GripBit::FullGrip, GripBit::AllHands | GripBit::AllFeet, 0.14f, 0.16f};
    Cfg.Tricks[1] = {2, "Superman",     {-0.35f, 0.0f, 0.28f}, {1.15f, 1.28f, 1.20f}, GripBit::AllHands, GripBit::AllHands | GripBit::AllFeet, 0.20f, 0.24f};
    Cfg.Tricks[2] = {3, "Namaskara",    {0.02f, 0.0f, 0.14f},  {1.05f, 1.05f, 1.05f}, GripBit::AllFeet | GripBit::Seat, GripBit::AllHands | GripBit::AllFeet, 0.18f, 0.22f};
    Cfg.Tricks[3] = {4, "Cordova",      {0.18f, 0.0f, 0.24f},  {1.12f, 1.18f, 1.10f}, GripBit::AllHands, GripBit::AllHands | GripBit::AllFeet, 0.22f, 0.25f};
    Cfg.Tricks[4] = {5, "HuliPounce",   {-0.05f, 0.0f, 0.10f}, {0.92f, 0.90f, 0.95f}, GripBit::AllHands | GripBit::AllFeet, GripBit::AllHands | GripBit::AllFeet, 0.16f, 0.18f};
    return Cfg;
}

} // namespace mm::sim
