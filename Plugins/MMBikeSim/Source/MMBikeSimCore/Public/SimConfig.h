#pragma once

#include "MMBikeSimApi.h"
#include "SimTypes.h"
#include <array>

namespace mm::sim {

struct FSurfaceConfig {
    float DryMuLong = 0.9f;
    float DryMuLat = 0.85f;
    float WetMuScale = 0.7f;
    float RollingDrag = 0.03f;
    float SinkageMeters = 0.01f;
    float RutRate = 0.2f;
};

struct FTyreCompoundConfig {
    std::array<float, static_cast<size_t>(ESurfaceType::Count)> MuScale{};
    std::array<float, static_cast<size_t>(ESurfaceType::Count)> DragScale{};
    float PeakSlipLong = 0.16f;
    float PeakSlipLatRad = 0.20f;
    float CamberThrustCoeff = 0.55f;
    float LoadSensitivity = 0.12f;
    float LoadRefN = 1800.0f;
    float RelaxLongM = 0.16f;
    float RelaxLatM = 0.22f;
};

struct FSuspensionEndConfig {
    Vec3 MountLocal{};            // Suspension upper mount in bike local frame
    float RakeRad = 0.0f;         // Fork tilt angle (0 for rear)
    float MaxTravelM = 0.30f;
    float PreloadM = 0.03f;
    float SpringRateNPerM = 16000.0f;
    float RisingRateA1 = 0.35f;
    float RisingRateA2 = 0.45f;
    float BumpStopStiffnessN = 18000.0f;
    float CompDampLowNsPerM = 1400.0f;
    float CompDampHighNsPerM = 2800.0f;
    float CompKneeSpeedMs = 1.6f;
    float ReboundDampNsPerM = 2400.0f;
    float WheelRadiusM = 0.33f;
    float WheelInertiaKgM2 = 0.55f;
    int8_t CompClicks = 10;       // 0..20 (10 = neutral 1.0x)
    int8_t ReboundClicks = 10;    // 0..20
    float FreestyleReboundPopBonus = 0.0f; // 0..0.15
};

struct FBikePhysicsConfig {
    EBikeClass BikeClass = EBikeClass::FourStroke250F;
    float DryMassKg = 105.0f;
    float RiderMassKg = 75.0f;
    Vec3 ChassisInertia{20.0f, 41.0f, 35.0f};
    Vec3 RiderBaseInertia{8.0f, 10.0f, 6.0f};
    Vec3 RiderNeutralLocal{-0.12f, 0.0f, 0.42f};
    float WheelbaseM = 1.48f;

    FSuspensionEndConfig FrontSusp{};
    FSuspensionEndConfig RearSusp{};

    // Drivetrain
    float IdleRPM = 1800.0f;
    float RedlineRPM = 12500.0f;
    float EngineInertiaKgM2 = 0.045f;
    float EngineBrakingScale = 0.85f;
    std::array<float, 16> TorqueCurveNm{};
    uint8_t NumGears = 5;
    std::array<float, 6> GearRatios{2.35f, 1.78f, 1.42f, 1.16f, 0.96f, 0.82f};
    float PrimaryRatio = 3.1f;
    float FinalDriveRatio = 3.7f;
    float ClutchMaxTorqueNm = 220.0f;
    float ClutchStiffness = 3.5f;
    float ShiftCutSec = 0.06f;

    // Brakes & controls
    float FrontBrakeMaxNm = 750.0f;
    float RearBrakeMaxNm = 550.0f;
    float MaxLeanRad = 54.0f * kDegToRad;
    float AirPitchTorqueNm = 260.0f;
    float AirRollTorqueNm = 180.0f;
    float AirYawTorqueNm = 170.0f;
    float AeroDragCoeff = 0.58f;
    float TrickRecoveryScale = 1.0f;
    float PreloadPopBonusScale = 1.0f;
};

struct FTrickPhysicsModifier {
    uint16_t TrickId = 0;
    const char* Name = "None";
    Vec3 RiderOffsetDelta{};
    Vec3 InertiaScale{1.0f, 1.0f, 1.0f};
    uint8_t ActiveGripMask = GripBit::FullGrip;
    uint8_t RequiredLandingGrips = GripBit::AllHands | GripBit::AllFeet;
    float EnterSec = 0.18f;
    float RecoverSec = 0.22f;
};

struct FAssistConfig {
    bool bOneStickRider = false;
    bool bAutoClutch = false;
    bool bAutoShift = false;
    bool bArcadePreloadButton = false;
    float StabilityAssist = 0.15f;     // [0..1]
    float TractionControl = 0.0f;      // [0..1]
    float LandingAssist = 0.0f;        // [0..1]
    float WheelieBandDeg = 4.0f;
};

struct FSimConfig {
    FBikePhysicsConfig Bike{};
    FTyreCompoundConfig Tyre{};
    FAssistConfig Assists{};
    std::array<FSurfaceConfig, static_cast<size_t>(ESurfaceType::Count)> Surfaces{};
    std::array<FTrickPhysicsModifier, 8> Tricks{};
    uint8_t NumTricks = 0;

    const FSurfaceConfig& Surface(ESurfaceType T) const {
        const size_t Idx = static_cast<size_t>(T);
        return Surfaces[Idx < Surfaces.size() ? Idx : 0];
    }

    const FTrickPhysicsModifier* FindTrick(uint16_t Id) const {
        for (uint8_t i = 0; i < NumTricks; ++i) {
            if (Tricks[i].TrickId == Id) return &Tricks[i];
        }
        return nullptr;
    }
};

MMBIKESIMCORE_API FBikePhysicsConfig MakeBikePreset(EBikeClass Class);
MMBIKESIMCORE_API FTyreCompoundConfig MakeTyreCompoundPreset(ETyreCompound Compound);
MMBIKESIMCORE_API FAssistConfig MakeAssistPreset(EControlPreset Preset);
MMBIKESIMCORE_API FSimConfig MakeDefaultSimConfig(EBikeClass BikeClass, EControlPreset ControlPreset,
                                                  ETyreCompound Compound = ETyreCompound::Intermediate);

} // namespace mm::sim
