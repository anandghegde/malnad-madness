#include "Drivetrain.h"
#include <algorithm>
#include <cmath>

namespace mm::sim {

float SampleEngineTorqueNm(const FBikePhysicsConfig& Bike, float Rpm, float Throttle) {
    const float Span = std::max(100.0f, Bike.RedlineRPM - Bike.IdleRPM);
    const float Norm = Clamp((Rpm - Bike.IdleRPM) / Span, 0.0f, 1.0f);
    const float Pos = Norm * 15.0f;
    const int Idx0 = static_cast<int>(Pos);
    const int Idx1 = std::min(15, Idx0 + 1);
    const float Frac = Pos - static_cast<float>(Idx0);
    const float WOT = Lerp(Bike.TorqueCurveNm[Idx0], Bike.TorqueCurveNm[Idx1], Frac);

    if (Rpm >= Bike.RedlineRPM) {
        return -8.0f * Bike.EngineBrakingScale; // Rev limiter spark cut
    }

    const float EngBrake = -Bike.TorqueCurveNm[7] * 0.28f * Bike.EngineBrakingScale * (0.3f + 0.7f * Norm);
    return Lerp(EngBrake, WOT, Clamp(Throttle, 0.0f, 1.0f));
}

FDrivetrainResult StepDrivetrain(
    const FSimConfig& Cfg,
    FSimState& InOutState,
    const FSimInput& Input,
    float RearTyreReactionTorqueNm,
    float Dt) {
    const FBikePhysicsConfig& Bike = Cfg.Bike;
    FDrivetrainResult Out{};

    // Gearbox shift handling
    if (InOutState.ShiftTimer > 0.0f) {
        InOutState.ShiftTimer = std::max(0.0f, InOutState.ShiftTimer - Dt);
    } else {
        int8_t Shift = Input.ShiftDelta;
        if (Cfg.Assists.bAutoShift) {
            if (InOutState.EngineRPM > Bike.RedlineRPM * 0.90f && InOutState.CurrentGear < Bike.NumGears) {
                Shift = 1;
            } else if (InOutState.EngineRPM < Bike.IdleRPM + (Bike.RedlineRPM - Bike.IdleRPM) * 0.30f &&
                       InOutState.CurrentGear > 1) {
                Shift = -1;
            }
        }
        if (Shift != 0) {
            const int NextGear = std::clamp(static_cast<int>(InOutState.CurrentGear) + Shift,
                                            1, static_cast<int>(Bike.NumGears));
            if (NextGear != InOutState.CurrentGear) {
                InOutState.CurrentGear = static_cast<uint8_t>(NextGear);
                InOutState.ShiftTimer = Bike.ShiftCutSec;
            }
        }
    }

    const float GearRatio = Bike.GearRatios[std::clamp<size_t>(InOutState.CurrentGear - 1, 0, 5)];
    const float TotalRatio = GearRatio * Bike.PrimaryRatio * Bike.FinalDriveRatio;

    // Effective throttle (cut during shift; TC trims when rear slip exceeds peak)
    float EffThrottle = (InOutState.ShiftTimer > 0.0f) ? 0.0f : Clamp(Input.Throttle, 0.0f, 1.0f);
    if (Cfg.Assists.TractionControl > 0.0f && InOutState.RearWheel.bGrounded) {
        const float ExcessSlip = std::fabs(InOutState.RearWheel.SlipLongFiltered) - Cfg.Tyre.PeakSlipLong * 1.15f;
        if (ExcessSlip > 0.0f) {
            const float Trim = Clamp(ExcessSlip * 2.5f * Cfg.Assists.TractionControl, 0.0f, 0.75f);
            EffThrottle *= (1.0f - Trim);
        }
    }

    // Wet clutch engagement (1 = fully locked, 0 = disengaged)
    float ClutchEngage = 1.0f - Clamp(Input.Clutch, 0.0f, 1.0f);
    if (Cfg.Assists.bAutoClutch) {
        const float LaunchBand = Clamp((InOutState.EngineRPM - Bike.IdleRPM) / 2200.0f, 0.15f, 1.0f);
        if (EffThrottle > 0.05f && InOutState.RearWheel.SpinRate < 8.0f) {
            ClutchEngage = std::min(ClutchEngage, LaunchBand);
        } else if (InOutState.EngineRPM < Bike.IdleRPM * 1.15f && EffThrottle < 0.05f) {
            ClutchEngage = 0.0f; // Anti-stall
        }
    }
    if (InOutState.ShiftTimer > 0.0f) {
        ClutchEngage *= 0.1f;
    }

    // Independent front & rear/stunt brakes (oppose wheel rotation direction)
    const float PrevRearSpin = InOutState.RearWheel.SpinRate;
    const float RearBrakeInput = Clamp(Input.RearBrake, 0.0f, 1.0f);
    const float FrontBrakeInput = Clamp(Input.FrontBrake, 0.0f, 1.0f);
    Out.FrontBrakeTorqueNm = FrontBrakeInput * Bike.FrontBrakeMaxNm;
    Out.RearBrakeTorqueNm = RearBrakeInput * Bike.RearBrakeMaxNm;
    const float RearBrakeSigned = (std::fabs(PrevRearSpin) > 0.05f)
        ? -std::copysign(Out.RearBrakeTorqueNm, PrevRearSpin)
        : 0.0f;

    // Semi-implicit wet clutch coupling between engine inertia and rear wheel inertia
    // Prevents stiff explicit-Euler oscillation when wheel is unloaded (airborne / low grip).
    const float EngInertia = std::max(0.005f, Bike.EngineInertiaKgM2);
    const float WheelInertia = std::max(0.05f, Bike.RearSusp.WheelInertiaKgM2);
    const float OmegaEng = InOutState.EngineRPM * (kTwoPi / 60.0f);
    const float EngTorque = SampleEngineTorqueNm(Bike, InOutState.EngineRPM, EffThrottle);

    const float OmegaEngFree = OmegaEng + (EngTorque / EngInertia) * Dt;
    const float OmegaWheelFree = PrevRearSpin + ((-RearTyreReactionTorqueNm + RearBrakeSigned) / WheelInertia) * Dt;
    const float SlipOmegaFree = OmegaEngFree - OmegaWheelFree * TotalRatio;

    const float InvEffInertia = (1.0f / EngInertia) + (TotalRatio * TotalRatio) / WheelInertia;
    const float ImplicitDenom = 1.0f + Bike.ClutchStiffness * Dt * InvEffInertia;
    const float MaxClutch = Bike.ClutchMaxTorqueNm * ClutchEngage;
    // Slipper / back-torque limit prevents rear wheel lockup on hard downshifts or moving landings;
    // with auto-clutch on-throttle, don't engine-brake the rear wheel while the engine spools up to match wheel speed.
    float BackTorqueScale = 1.0f;
    if (Cfg.Assists.bAutoClutch && EffThrottle > 0.05f) {
        BackTorqueScale = std::max(0.0f, 1.0f - EffThrottle);
    }
    const float MaxBackTorque = std::max(8.0f, Bike.TorqueCurveNm[7] * 0.45f * Bike.EngineBrakingScale) * ClutchEngage * BackTorqueScale;
    float ClutchTorqueEng = Clamp((Bike.ClutchStiffness * SlipOmegaFree) / ImplicitDenom, -MaxBackTorque, MaxClutch);

    // Idle anti-stall guard: with closed throttle at idle, never inject phantom idle-clamp energy into the wheel
    // (still permits negative engine-braking torque when the wheel overruns the engine).
    if (EffThrottle < 0.02f && InOutState.EngineRPM <= Bike.IdleRPM * 1.15f && ClutchTorqueEng > 0.0f) {
        ClutchTorqueEng = 0.0f;
    }

    const float NextOmegaEng = Clamp(OmegaEngFree - (ClutchTorqueEng / EngInertia) * Dt,
                                     Bike.IdleRPM * (kTwoPi / 60.0f),
                                     Bike.RedlineRPM * 1.04f * (kTwoPi / 60.0f));
    InOutState.EngineRPM = NextOmegaEng * (60.0f / kTwoPi);
    InOutState.ClutchSlip = OmegaEng - PrevRearSpin * TotalRatio;

    Out.RearDriveTorqueNm = ClutchTorqueEng * TotalRatio;

    float NewRearSpin = OmegaWheelFree + (Out.RearDriveTorqueNm / WheelInertia) * Dt;
    if (RearBrakeInput > 0.1f && PrevRearSpin * NewRearSpin < 0.0f) {
        NewRearSpin = 0.0f;
    }
    InOutState.RearWheel.SpinRate = Clamp(NewRearSpin, -40.0f, 180.0f);
    Out.DeltaRearWheelSpinRadS = InOutState.RearWheel.SpinRate - PrevRearSpin;

    return Out;
}

} // namespace mm::sim
