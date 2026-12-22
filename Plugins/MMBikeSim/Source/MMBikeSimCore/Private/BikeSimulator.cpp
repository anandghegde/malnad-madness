#include "BikeSimulator.h"
#include "Drivetrain.h"
#include "RiderBody.h"
#include "Suspension.h"
#include "TyreModel.h"
#include <cmath>

namespace mm::sim {

FSimState BikeSimulator::MakeInitialState(const Vec3& Pos, const Quat& Orient, const FSimConfig& Cfg) {
    FSimState S{};
    S.Position = Pos;
    S.Orientation = Orient.Normalized();
    S.EngineRPM = Cfg.Bike.IdleRPM;
    S.CurrentGear = 1;
    S.GripMask = GripBit::FullGrip;
    return S;
}

FSimStepEvents BikeSimulator::Step(
    FSimState& State,
    const FSimInput& RawInput,
    const FSimConfig& Cfg,
    const ITerrainQuery& Terrain,
    float Dt) {
    FSimStepEvents Events{};
    ++State.Tick;

    const FBikePhysicsConfig& Bike = Cfg.Bike;
    const float TotalMass = Bike.DryMassKg + Bike.RiderMassKg;
    if (State.LandingCooldown > 0.0f) {
        State.LandingCooldown = std::max(0.0f, State.LandingCooldown - Dt);
    }

    // 1. Input & Assist Pre-Processing
    FSimInput Input = RawInput;
    Input.SteerLean = Clamp(Input.SteerLean, -1.0f, 1.0f);
    Input.RiderX = Clamp(Input.RiderX, -1.0f, 1.0f);
    Input.RiderY = Clamp(Input.RiderY, -1.0f, 1.0f);
    Input.Throttle = Clamp(Input.Throttle, 0.0f, 1.0f);
    Input.FrontBrake = Clamp(Input.FrontBrake, 0.0f, 1.0f);
    Input.RearBrake = Clamp(Input.RearBrake, 0.0f, 1.0f);
    Input.Clutch = Clamp(Input.Clutch, 0.0f, 1.0f);

    const bool bWasGrounded = (State.FrontWheel.bGrounded != 0) || (State.RearWheel.bGrounded != 0);
    if (Cfg.Assists.bOneStickRider) {
        Input.RiderY = -Input.SteerLean * 0.75f;
        Input.RiderX = Clamp((Input.Throttle - Input.FrontBrake) * 0.5f, -0.7f, 0.7f);
    }

    // 2. Rider Body, Pre-load & Trick Update
    const FRiderStepResult Rider = StepRiderBody(Cfg, State, Input, bWasGrounded, Dt);

    // 3. Wheel & Suspension Queries
    const FSuspensionQueryResult FrontS = SolveSuspensionEnd(
        Bike.FrontSusp, State.Position, State.Orientation, State.LinearVel, State.AngularVel,
        State.FrontWheel, Terrain, Dt);
    const FSuspensionQueryResult RearS = SolveSuspensionEnd(
        Bike.RearSusp, State.Position, State.Orientation, State.LinearVel, State.AngularVel,
        State.RearWheel, Terrain, Dt);

    const bool bAnyGrounded = FrontS.bGrounded || RearS.bGrounded;
    const bool bBothGrounded = FrontS.bGrounded && RearS.bGrounded;
    Events.FrontNormalLoadN = FrontS.NormalForceN;
    Events.RearNormalLoadN = RearS.NormalForceN;

    const Vec3 BikeFwd = State.Orientation.Forward();
    const Vec3 BikeLeft = State.Orientation.Left();
    const Vec3 BikeUp = State.Orientation.Up();

    Vec3 SurfaceNormal{0.0f, 0.0f, 1.0f};
    if (bBothGrounded) {
        SurfaceNormal = Normalize(FrontS.Hit.Normal + RearS.Hit.Normal, {0.0f, 0.0f, 1.0f});
    } else if (FrontS.bGrounded) {
        SurfaceNormal = FrontS.Hit.Normal;
    } else if (RearS.bGrounded) {
        SurfaceNormal = RearS.Hit.Normal;
    }

    // Wall-ride detection (surface tilted > 55 deg from flat)
    if (bAnyGrounded && SurfaceNormal.Z < 0.57f) {
        State.Flags |= StateFlag::WallRiding;
        Events.bWallRideActive = true;
    } else {
        State.Flags &= ~StateFlag::WallRiding;
    }

    // 4. Compute wheel steer direction & contact patch velocities
    const float Speed = Length(State.LinearVel);
    const float SpeedSteerScale = Clamp(1.0f - Speed / 32.0f, 0.22f, 1.0f);
    const float DesiredSteer = -Input.SteerLean * (24.0f * kDegToRad) * SpeedSteerScale;
    const bool bIsWallRidingNow = ((State.Flags & StateFlag::WallRiding) != 0);
    const float CounterSteer = bIsWallRidingNow ? 0.0f : (-State.RearWheel.SlipLatFiltered * 0.45f);
    State.FrontWheel.SteerAngle = Clamp(DesiredSteer + CounterSteer, -35.0f * kDegToRad, 35.0f * kDegToRad);

    const Quat FrontSteerQ = Quat::FromAxisAngle(BikeUp, State.FrontWheel.SteerAngle);
    const Vec3 FrontWheelFwd = FrontSteerQ.Rotate(BikeFwd);

    const Vec3 ComWorld = State.Position + State.Orientation.Rotate(Rider.CombinedComLocal);
    const Vec3 RFront = FrontS.ContactPointWorld - ComWorld;
    const Vec3 RRear = RearS.ContactPointWorld - ComWorld;
    const Vec3 VFrontContact = State.LinearVel + Cross(State.AngularVel, RFront);
    const Vec3 VRearContact = State.LinearVel + Cross(State.AngularVel, RRear);

    // 5. Tyre Forces & Drivetrain
    const FTyreForceResult FrontTyre = SolveTyreForces(
        Cfg, FrontS.Hit, FrontWheelFwd, BikeUp, VFrontContact,
        Bike.FrontSusp.WheelRadiusM, FrontS.NormalForceN, State.FrontWheel, Dt);
    const FTyreForceResult RearTyre = SolveTyreForces(
        Cfg, RearS.Hit, BikeFwd, BikeUp, VRearContact,
        Bike.RearSusp.WheelRadiusM, RearS.NormalForceN, State.RearWheel, Dt);

    Events.MaxWheelSlip = std::max(FrontTyre.CombinedSlipMag, RearTyre.CombinedSlipMag);

    const FDrivetrainResult Drive = StepDrivetrain(Cfg, State, Input, RearTyre.TyreReactionTorqueNm, Dt);

    // Update front wheel spin from ground rolling & front brake
    if (FrontS.bGrounded) {
        const float FrontBrakeSigned = (std::fabs(State.FrontWheel.SpinRate) > 0.05f)
            ? -std::copysign(Drive.FrontBrakeTorqueNm, State.FrontWheel.SpinRate)
            : 0.0f;
        const float NetFrontT = -FrontTyre.TyreReactionTorqueNm + FrontBrakeSigned;
        State.FrontWheel.SpinRate = Clamp(
            State.FrontWheel.SpinRate + (NetFrontT / Bike.FrontSusp.WheelInertiaKgM2) * Dt, -40.0f, 180.0f);
    } else if (Input.FrontBrake > 0.05f) {
        const float BrakeDecel = (Drive.FrontBrakeTorqueNm / Bike.FrontSusp.WheelInertiaKgM2) * Dt;
        if (std::fabs(State.FrontWheel.SpinRate) <= BrakeDecel) State.FrontWheel.SpinRate = 0.0f;
        else State.FrontWheel.SpinRate -= std::copysign(BrakeDecel, State.FrontWheel.SpinRate);
    }

    // 6. Accumulate World Forces & Torques
    Vec3 ForceWorld{0.0f, 0.0f, -TotalMass * kGravity};
    Vec3 TorqueWorld{};

    // Rider coupling forces
    ForceWorld += State.Orientation.Rotate(Rider.ReactionForceLocal);
    TorqueWorld += State.Orientation.Rotate(Rider.ReactionTorqueLocal);

    // Suspension normal + tyre forces at wheel contact points
    if (FrontS.bGrounded) {
        const Vec3 F = FrontS.Hit.Normal * FrontS.NormalForceN + FrontTyre.ForceWorld;
        ForceWorld += F;
        TorqueWorld += Cross(RFront, F);
    }
    if (RearS.bGrounded) {
        const Vec3 F = RearS.Hit.Normal * RearS.NormalForceN + RearTyre.ForceWorld;
        ForceWorld += F;
        TorqueWorld += Cross(RRear, F);
    }

    // Pre-load launch impulse (upward-biased off ramp lip so popping lifts without braking forward speed)
    if (Rider.bPreloadPopTriggered && bAnyGrounded) {
        const Vec3 PopDir = Normalize(SurfaceNormal + Vec3{0.0f, 0.0f, 1.5f}, SurfaceNormal);
        State.LinearVel += PopDir * (Rider.PreloadPopImpulseNs / TotalMass);
        Events.bPreloadPopped = true;
    }

    // Ground stabilization (lean PD relative to surface normal) vs. Airborne control & gyro
    const Vec3 OmegaLocal = State.Orientation.Unrotate(State.AngularVel);
    Vec3 ControlTorqueLocal{};

    if (bAnyGrounded) {
        Vec3 FwdProj = Normalize(BikeFwd - SurfaceNormal * Dot(BikeFwd, SurfaceNormal), BikeFwd);
        Vec3 SurfLeft = Normalize(Cross(SurfaceNormal, FwdProj), BikeLeft);
        const float CurrentRoll = std::atan2(-Dot(BikeUp, SurfLeft), Dot(BikeUp, SurfaceNormal));

        // On banked berms & vertical walls (Savu Baavi), lean naturally up-slope so net gravity + normal
        // force passes cleanly through the contact patch without overturning the bike down-wall.
        const bool bWallRiding = ((State.Flags & StateFlag::WallRiding) != 0);
        const float WallModeScale = bWallRiding ? 0.25f : 1.0f;
        const float SpeedLeanFactor = Clamp(Speed / 7.0f, 0.15f, 1.0f);
        const float RiderTargetRoll = Input.SteerLean * Bike.MaxLeanRad * SpeedLeanFactor * WallModeScale;

        const float GravityLatAcc = Dot({0.0f, 0.0f, -kGravity}, SurfLeft);
        const float TotalNormNow = FrontS.NormalForceN + RearS.NormalForceN;
        const float BankEqRoll = Clamp(
            std::atan2(TotalMass * GravityLatAcc, std::max(TotalNormNow, TotalMass * kGravity * 0.85f)),
            -38.0f * kDegToRad, 38.0f * kDegToRad);
        const float TargetRoll = Clamp(RiderTargetRoll + BankEqRoll, -Bike.MaxLeanRad, Bike.MaxLeanRad);

        const float KpRoll = bWallRiding ? 2400.0f : Lerp(950.0f, 1750.0f, Cfg.Assists.StabilityAssist);
        const float KdRoll = bWallRiding ? 420.0f : Lerp(160.0f, 340.0f, Cfg.Assists.StabilityAssist);
        // Residual gravity overturning feed-forward (vanishes exactly at CurrentRoll == BankEqRoll)
        const float ResidualGravityRollFF =
            (TotalMass * GravityLatAcc * std::cos(CurrentRoll) - TotalNormNow * std::sin(CurrentRoll)) * 0.58f;
        const float WallFF = bWallRiding ? Clamp(ResidualGravityRollFF, -1200.0f, 1200.0f) : 0.0f;
        ControlTorqueLocal.X = KpRoll * (TargetRoll - CurrentRoll) - KdRoll * OmegaLocal.X + WallFF;

        // Scrub detection when leaned hard at speed
        if (std::fabs(CurrentRoll) > 32.0f * kDegToRad && Speed > 12.0f) {
            State.Flags |= StateFlag::Scrubbing;
            Events.bScrubDetected = true;
        } else {
            State.Flags &= ~StateFlag::Scrubbing;
        }

        // Yaw turning torque around SurfaceNormal (so wall/berm lean never fights curved-surface curvature spin!)
        float DesiredSurfaceYawRate = -RiderTargetRoll * Clamp(Speed / 9.0f, 0.2f, 1.6f) * 1.1f;
        if (bWallRiding && std::fabs(Input.SteerLean) < 0.05f) {
            const Vec3 WallUp = Normalize(Vec3{0.0f, 0.0f, 1.0f} - SurfaceNormal * SurfaceNormal.Z, {0.0f, 0.0f, 1.0f});
            const float SignUp = Dot(WallUp, SurfLeft);
            const float TargetFwdUp = Clamp(-State.LinearVel.Z * 0.08f, -0.12f, 0.16f);
            const float HeadingErr = TargetFwdUp - Dot(BikeFwd, WallUp);
            DesiredSurfaceYawRate += SignUp * Clamp(HeadingErr * 3.5f, -1.5f, 1.5f);
        }
        const float SurfaceYawRate = Dot(State.AngularVel, SurfaceNormal);
        const float YawGain = bWallRiding ? 450.0f : 220.0f;
        TorqueWorld += SurfaceNormal * (YawGain * (DesiredSurfaceYawRate - SurfaceYawRate));

        // Single-wheel balance band for wheelies/manuals/stoppies
        if (!bBothGrounded) {
            const float BandRad = Cfg.Assists.WheelieBandDeg * kDegToRad;
            const float PitchRad = std::asin(Clamp(-Dot(BikeFwd, SurfaceNormal), -1.0f, 1.0f));
            const float TargetPitch = -22.0f * kDegToRad; // Wheelie sweet spot
            if (RearS.bGrounded && std::fabs(PitchRad - TargetPitch) < BandRad) {
                ControlTorqueLocal.Y += -95.0f * OmegaLocal.Y;
            }
            // Rider pitch input helps initiate / hold wheelies
            ControlTorqueLocal.Y += Input.RiderX * 140.0f;
        } else {
            // Mild pitch damping when both wheels planted
            ControlTorqueLocal.Y += -35.0f * OmegaLocal.Y;
        }
    } else {
        // Airborne control: rider rotates bike via inertia-scaled torques
        ControlTorqueLocal.X = Input.SteerLean * Bike.AirRollTorqueNm - 20.0f * OmegaLocal.X;
        ControlTorqueLocal.Y = Input.RiderX * Bike.AirPitchTorqueNm - 18.0f * OmegaLocal.Y;
        ControlTorqueLocal.Z = (-Input.SteerLean * 0.6f + Input.RiderY * 0.7f) * Bike.AirYawTorqueNm - 16.0f * OmegaLocal.Z;

        // Wheel gyroscopic pitch reaction (PHY-08): +dOmega_wheel -> -pitch (nose UP)
        // Full authority under active throttle (panic rev) or rear-brake tap; gentle when coasting freewheel.
        const bool bActiveAirWheelInput = (Input.Throttle > 0.05f) || (Input.RearBrake > 0.05f);
        const float GyroGain = bActiveAirWheelInput ? 1.6f : 0.20f;
        const float GyroTorqueY = -(Bike.RearSusp.WheelInertiaKgM2 * Drive.DeltaRearWheelSpinRadS) / Dt;
        ControlTorqueLocal.Y += Clamp(GyroTorqueY * GyroGain, -6000.0f, 6000.0f);

        // Landing assist gentle roll & pitch leveling when player releases tricks near touchdown
        if (Cfg.Assists.LandingAssist > 0.0f && State.ActiveTrickId == 0 && State.LinearVel.Z < -1.5f) {
            const float RollErr = std::atan2(-BikeUp.Y, std::max(0.1f, BikeUp.Z));
            const float PitchUpRad = std::asin(Clamp(BikeFwd.Z, -1.0f, 1.0f));
            ControlTorqueLocal.X += (-RollErr * 180.0f - 30.0f * OmegaLocal.X) * Cfg.Assists.LandingAssist;
            ControlTorqueLocal.Y += (PitchUpRad * 220.0f - 45.0f * OmegaLocal.Y) * Cfg.Assists.LandingAssist;
        }
    }
    TorqueWorld += State.Orientation.Rotate(ControlTorqueLocal);

    // 7. Quadratic Aerodynamic Drag & Sahyadri Wall Map-Edge Launch (WLD-11)
    if (Speed > 0.1f) {
        const float AirDensity = 1.18f;
        const float DragMag = 0.5f * AirDensity * Bike.AeroDragCoeff * Speed * Speed;
        ForceWorld -= (State.LinearVel / Speed) * DragMag;
    }

    Vec3 LaunchVel{};
    if (Terrain.IsInSahyadriLaunchZone(State.Position, LaunchVel)) {
        State.LinearVel = LaunchVel;
        State.Flags |= StateFlag::Bailed;
        Events.bBailedThisStep = true;
        Events.bSahyadriLaunched = true;
    }

    // 8. Symplectic Euler Integration with gyroscopic term
    State.LinearVel += (ForceWorld / TotalMass) * Dt;
    State.Position += State.LinearVel * Dt;

    const Vec3 TorqueLocal = State.Orientation.Unrotate(TorqueWorld);
    const Vec3 IOmega = Rider.EffectiveInertiaLocal.Mul(OmegaLocal);
    const Vec3 GyroLocal = Cross(OmegaLocal, IOmega);
    const Vec3 AngAccelLocal = Rider.EffectiveInertiaLocal.Inverse().Mul(TorqueLocal - GyroLocal);
    const Vec3 NextOmegaLocal = OmegaLocal + AngAccelLocal * Dt;
    State.AngularVel = State.Orientation.Rotate(NextOmegaLocal);
    State.Orientation = IntegrateQuatWorldAngVel(State.Orientation, State.AngularVel, Dt);

    // 9. Air-time tracking, Landing Quality Grading (STN-04) & Bail Detection (PHY-13)
    const float TotalNormalN = FrontS.NormalForceN + RearS.NormalForceN;
    State.LastNormalLoadN = TotalNormalN;

    if (!bAnyGrounded) {
        State.AirTime += Dt;
    } else {
        if (!bWasGrounded && State.AirTime >= 0.25f && State.LandingCooldown <= 0.0f) {
            const Vec3 FwdNew = State.Orientation.Forward();
            const Vec3 UpNew = State.Orientation.Up();
            const float AlignDot = Clamp(Dot(UpNew, SurfaceNormal), -1.0f, 1.0f);
            const float TiltDeg = std::acos(AlignDot) * kRadToDeg;

            const Vec3 VelTangent = State.LinearVel - SurfaceNormal * Dot(State.LinearVel, SurfaceNormal);
            const float VelTanLen = Length(VelTangent);
            float YawErrDeg = 0.0f;
            if (VelTanLen > 2.0f) {
                const Vec3 FwdTan = Normalize(FwdNew - SurfaceNormal * Dot(FwdNew, SurfaceNormal), FwdNew);
                YawErrDeg = std::acos(Clamp(Dot(FwdTan, VelTangent / VelTanLen), -1.0f, 1.0f)) * kRadToDeg;
            }

            const bool bFlowBonus = ((State.Flags & StateFlag::FullGaali) != 0) &&
                                    ((State.Flags & StateFlag::SimPure) == 0);
            const float BonusDeg = bFlowBonus ? 3.0f : 0.0f;

            Events.PeakLandingImpulseN = TotalNormalN;
            if (Rider.bMissingLandingGrips || TiltDeg > (38.0f + BonusDeg) || YawErrDeg > 45.0f || TotalNormalN > 28000.0f) {
                Events.LandingGrade = ELandingGrade::Bail;
                Events.bBailedThisStep = true;
                State.Flags |= StateFlag::Bailed;
            } else if (TiltDeg <= (14.0f + BonusDeg) && YawErrDeg <= 14.0f) {
                Events.LandingGrade = ELandingGrade::Perfect;
            } else if (TiltDeg <= (24.0f + BonusDeg) && YawErrDeg <= 26.0f) {
                Events.LandingGrade = ELandingGrade::Good;
            } else {
                Events.LandingGrade = ELandingGrade::SketchySave;
            }
            State.LandingCooldown = 0.20f;
        }
        State.AirTime = 0.0f;
    }

    // Grounded tip-over bail check (ignored during wall-rides relative to wall normal)
    if (bAnyGrounded && Dot(State.Orientation.Up(), SurfaceNormal) < 0.25f) {
        State.Flags |= StateFlag::Bailed;
        Events.bBailedThisStep = true;
    }

    return Events;
}

} // namespace mm::sim
