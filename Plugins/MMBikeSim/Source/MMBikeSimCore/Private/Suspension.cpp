#include "Suspension.h"
#include <cmath>

namespace mm::sim {

static float ClickScale(int8_t Clicks) {
    const float C = Clamp(static_cast<float>(Clicks), 0.0f, 20.0f);
    return Lerp(0.70f, 1.35f, C / 20.0f);
}

float ComputeSuspensionForce(const FSuspensionEndConfig& Cfg, float CompressionM, float CompressionVelMs) {
    const float S = Clamp(CompressionM, 0.0f, Cfg.MaxTravelM);
    const float U = (Cfg.MaxTravelM > 1e-4f) ? (S / Cfg.MaxTravelM) : 0.0f;

    const float Rising = 1.0f + Cfg.RisingRateA1 * U + Cfg.RisingRateA2 * U * U;
    float FSpring = Cfg.SpringRateNPerM * (S + Cfg.PreloadM) * Rising;

    if (U > 0.85f) {
        const float B = (U - 0.85f) / 0.15f;
        FSpring += Cfg.BumpStopStiffnessN * (B * B * B);
    }

    const float CompScale = ClickScale(Cfg.CompClicks);
    const float RebScale = ClickScale(Cfg.ReboundClicks);

    float FDamp = 0.0f;
    if (CompressionVelMs >= 0.0f) {
        if (CompressionVelMs <= Cfg.CompKneeSpeedMs) {
            FDamp = Cfg.CompDampLowNsPerM * CompScale * CompressionVelMs;
        } else {
            FDamp = (Cfg.CompDampLowNsPerM * Cfg.CompKneeSpeedMs +
                     Cfg.CompDampHighNsPerM * (CompressionVelMs - Cfg.CompKneeSpeedMs)) * CompScale;
        }
        if (U > 0.85f) {
            FDamp *= 1.6f; // Extra hydraulic bump-stop compression damping
        }
    } else {
        float UpperRelief = 1.0f;
        if (U < 0.50f && Cfg.FreestyleReboundPopBonus > 0.0f) {
            UpperRelief = 1.0f - Cfg.FreestyleReboundPopBonus;
        }
        FDamp = Cfg.ReboundDampNsPerM * RebScale * UpperRelief * CompressionVelMs;
    }

    return std::max(0.0f, FSpring + FDamp);
}

FSuspensionQueryResult SolveSuspensionEnd(
    const FSuspensionEndConfig& Cfg,
    const Vec3& ChassisPos,
    const Quat& ChassisOrient,
    const Vec3& ChassisLinVel,
    const Vec3& ChassisAngVel,
    FWheelState& InOutWheel,
    const ITerrainQuery& Terrain,
    float Dt) {
    FSuspensionQueryResult Out{};

    // Suspension extension axis in local frame (points downward-forward along fork rake)
    const Vec3 LocalAxis{std::sin(Cfg.RakeRad), 0.0f, -std::cos(Cfg.RakeRad)};
    const Vec3 WorldAxis = ChassisOrient.Rotate(LocalAxis);
    const Vec3 WorldFwd = ChassisOrient.Forward();
    const Vec3 WorldLeft = ChassisOrient.Left();

    const Vec3 MountOffsetWorld = ChassisOrient.Rotate(Cfg.MountLocal);
    const Vec3 MountWorld = ChassisPos + MountOffsetWorld;
    const float FullRayLen = Cfg.MaxTravelM + Cfg.WheelRadiusM;

    // 5-ray arc probe across wheel contact patch (center, fore, aft, left-shoulder, right-shoulder)
    const Vec3 Offsets[5] = {
        {0.0f, 0.0f, 0.0f},
        WorldFwd * (Cfg.WheelRadiusM * 0.35f),
        WorldFwd * (-Cfg.WheelRadiusM * 0.35f),
        WorldLeft * 0.045f,
        WorldLeft * -0.045f
    };

    float BestDist = 1e9f;
    FGroundHit BestHit{};
    for (int i = 0; i < 5; ++i) {
        const Vec3 Start = MountWorld + Offsets[i];
        const Vec3 End = Start + WorldAxis * FullRayLen;
        const FGroundHit H = Terrain.ProbeWheelRay(Start, End, Cfg.WheelRadiusM);
        if (H.bHit && H.Distance < BestDist) {
            BestDist = H.Distance;
            BestHit = H;
        }
    }

    const float PrevComp = InOutWheel.Compression;
    if (!BestHit.bHit) {
        // Droop wheel smoothly toward 0 compression when airborne
        const float Droop = std::max(0.0f, PrevComp - 3.0f * Dt);
        InOutWheel.CompressionVel = (Droop - PrevComp) / Dt;
        InOutWheel.Compression = Droop;
        InOutWheel.bGrounded = 0;
        Out.HubPosWorld = MountWorld + WorldAxis * (Cfg.MaxTravelM - Droop);
        return Out;
    }

    // ProbeWheelRay returns distance directly to the rut-displaced surface; RutDepth is kept on BestHit for telemetry/drag.
    const float EffectiveDist = std::max(0.0f, BestDist);
    const float NewComp = Clamp(FullRayLen - EffectiveDist, 0.0f, Cfg.MaxTravelM);
    float CompVel = 0.0f;
    if (InOutWheel.bGrounded != 0) {
        CompVel = (NewComp - PrevComp) / Dt;
    } else {
        // First tick of contact / spawn: use kinematic mount velocity into contact normal
        // to avoid a non-physical (NewComp / Dt) damping spike or rake horizontal-speed artifact.
        const Vec3 MountVel = ChassisLinVel + Cross(ChassisAngVel, MountOffsetWorld);
        CompVel = Dot(MountVel - BestHit.SurfaceVelocity, -BestHit.Normal);
    }
    const float RawForce = ComputeSuspensionForce(Cfg, NewComp, CompVel);

    // Project along contact normal so force responds cleanly on ramps, berms, and vertical walls
    const float CosAlign = std::max(0.25f, Dot(-WorldAxis, BestHit.Normal));
    Out.NormalForceN = RawForce * CosAlign;
    Out.Hit = BestHit;
    Out.ContactPointWorld = BestHit.Position;
    Out.HubPosWorld = MountWorld + WorldAxis * (Cfg.MaxTravelM - NewComp);
    Out.CompressionM = NewComp;
    Out.CompressionVelMs = CompVel;
    Out.bGrounded = true;
    Out.bBottomedOut = (NewComp >= Cfg.MaxTravelM * 0.96f);

    InOutWheel.Compression = NewComp;
    InOutWheel.CompressionVel = CompVel;
    InOutWheel.LastSurfaceId = static_cast<uint8_t>(BestHit.Surface);
    InOutWheel.bGrounded = 1;
    return Out;
}

} // namespace mm::sim
