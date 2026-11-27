#include "RiderBody.h"
#include <cmath>

namespace mm::sim {

FRiderStepResult StepRiderBody(
    const FSimConfig& Cfg,
    FSimState& InOutState,
    const FSimInput& Input,
    bool bAnyWheelGrounded,
    float Dt) {
    const FBikePhysicsConfig& Bike = Cfg.Bike;
    FRiderStepResult Out{};

    // 1. Trick state machine (only extends while airborne or transitioning back)
    const bool bFullGaaliAssist =
        ((InOutState.Flags & StateFlag::FullGaali) != 0) &&
        ((InOutState.Flags & StateFlag::SimPure) == 0);
    const float RecoveryMult = Bike.TrickRecoveryScale * (bFullGaaliAssist ? 1.15f : 1.0f);

    if (!bAnyWheelGrounded && Input.RequestedTrickId != 0 && Input.bHoldTrick != 0) {
        if (InOutState.ActiveTrickId == 0 || InOutState.TrickPhase < 0.05f) {
            InOutState.ActiveTrickId = Input.RequestedTrickId;
        }
    }

    Vec3 TrickOffset{};
    Vec3 TrickInertiaScale{1.0f, 1.0f, 1.0f};
    uint8_t GripMask = GripBit::FullGrip;
    uint8_t ReqLandingGrips = GripBit::AllHands | GripBit::AllFeet;

    if (const FTrickPhysicsModifier* Trick = Cfg.FindTrick(InOutState.ActiveTrickId)) {
        const bool bHoldingThis = (!bAnyWheelGrounded && Input.bHoldTrick != 0 &&
                                   Input.RequestedTrickId == InOutState.ActiveTrickId);
        if (bHoldingThis) {
            InOutState.TrickPhase = Clamp(InOutState.TrickPhase + Dt / std::max(0.05f, Trick->EnterSec), 0.0f, 1.0f);
        } else {
            InOutState.TrickPhase = Clamp(InOutState.TrickPhase - (Dt * RecoveryMult) / std::max(0.05f, Trick->RecoverSec), 0.0f, 1.0f);
            if (InOutState.TrickPhase <= 1e-4f) {
                InOutState.ActiveTrickId = 0;
            }
        }
        const float P = InOutState.TrickPhase;
        TrickOffset = Trick->RiderOffsetDelta * P;
        TrickInertiaScale = {
            Lerp(1.0f, Trick->InertiaScale.X, P),
            Lerp(1.0f, Trick->InertiaScale.Y, P),
            Lerp(1.0f, Trick->InertiaScale.Z, P)
        };
        if (P > 0.35f) {
            GripMask = Trick->ActiveGripMask;
            ReqLandingGrips = Trick->RequiredLandingGrips;
        }
    } else {
        InOutState.ActiveTrickId = 0;
        InOutState.TrickPhase = 0.0f;
    }

    InOutState.GripMask = GripMask;
    Out.bMissingLandingGrips = ((GripMask & ReqLandingGrips) != ReqLandingGrips);

    // 2. Pre-load charge & upward pop trigger (PHY-07)
    float PreloadZ = 0.0f;
    const bool bCharging = bAnyWheelGrounded && (
        (Cfg.Assists.bArcadePreloadButton && Input.bPreloadButton != 0) ||
        (!Cfg.Assists.bArcadePreloadButton && Input.RiderX < -0.55f));
    const bool bPopRequest = (
        (Cfg.Assists.bArcadePreloadButton && Input.bPreloadButton == 0 && InOutState.PreloadCharge > 0.25f) ||
        (!Cfg.Assists.bArcadePreloadButton && (Input.bPreloadFlickUp != 0 || Input.RiderX > 0.45f) && InOutState.PreloadCharge > 0.25f));

    if (bCharging) {
        InOutState.PreloadCharge = Clamp(InOutState.PreloadCharge + Dt / 0.30f, 0.0f, 1.0f);
        PreloadZ = -0.22f * InOutState.PreloadCharge;
    } else if (bPopRequest && bAnyWheelGrounded) {
        const float TotalMass = Bike.DryMassKg + Bike.RiderMassKg;
        // ~15-25% launch apex gain via upward vertical delta-v, boosted by Freestyle shock valving
        const float ValvingMult = 1.0f + Bike.RearSusp.FreestyleReboundPopBonus;
        const float PopDeltaV = (2.05f * InOutState.PreloadCharge) * Bike.PreloadPopBonusScale * ValvingMult;
        Out.PreloadPopImpulseNs = TotalMass * PopDeltaV;
        Out.bPreloadPopTriggered = true;
        InOutState.PreloadCharge = 0.0f;
        PreloadZ = 0.16f;
        InOutState.RiderOffset.Z = std::max(InOutState.RiderOffset.Z, 0.0f);
    } else {
        InOutState.PreloadCharge = std::max(0.0f, InOutState.PreloadCharge - Dt * 2.5f);
    }

    // 3. Rider spring-damper toward target local offset (Newton's 3rd law coupling)
    const Vec3 StickOffset{
        Clamp(Input.RiderX, -1.0f, 1.0f) * 0.30f,
        Clamp(Input.RiderY, -1.0f, 1.0f) * 0.28f,
        PreloadZ
    };
    const Vec3 TargetOffset = StickOffset + TrickOffset;

    constexpr float kRiderSpring = 4200.0f;
    constexpr float kRiderDamp = 950.0f;
    constexpr float kMaxMuscularForceN = 2200.0f;

    const Vec3 ForceOnRider = ClampMagnitude(
        (TargetOffset - InOutState.RiderOffset) * kRiderSpring - InOutState.RiderVel * kRiderDamp,
        kMaxMuscularForceN);

    const Vec3 RiderAccel = ForceOnRider / std::max(30.0f, Bike.RiderMassKg);
    InOutState.RiderVel += RiderAccel * Dt;
    InOutState.RiderOffset += InOutState.RiderVel * Dt;

    Out.ReactionForceLocal = -ForceOnRider;
    const Vec3 RiderPosLocal = Bike.RiderNeutralLocal + InOutState.RiderOffset;
    Out.ReactionTorqueLocal = Cross(RiderPosLocal, Out.ReactionForceLocal);
    Out.RiderSeparationM = Length(InOutState.RiderOffset - TargetOffset);

    // 4. Effective combined CoM & parallel-axis inertia tensor (chassis + rider + parametric trick modifier)
    const float TotalMass = Bike.DryMassKg + Bike.RiderMassKg;
    Out.CombinedComLocal = RiderPosLocal * (Bike.RiderMassKg / TotalMass);

    const Vec3 CombinedBaseI{
        (Bike.ChassisInertia.X + Bike.RiderBaseInertia.X) * TrickInertiaScale.X,
        (Bike.ChassisInertia.Y + Bike.RiderBaseInertia.Y) * TrickInertiaScale.Y,
        (Bike.ChassisInertia.Z + Bike.RiderBaseInertia.Z) * TrickInertiaScale.Z
    };
    const Mat3 BaseI = Mat3::Diagonal(CombinedBaseI);
    const Mat3 WithChassisShift = AddParallelAxisInertia(BaseI, Bike.DryMassKg, -Out.CombinedComLocal);
    Out.EffectiveInertiaLocal = AddParallelAxisInertia(WithChassisShift, Bike.RiderMassKg, RiderPosLocal - Out.CombinedComLocal);
    return Out;
}

} // namespace mm::sim
