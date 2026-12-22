#include "TyreModel.h"
#include <algorithm>
#include <cmath>

namespace mm::sim {

static float Pacejka(float Slip, float B, float C, float E) {
    const float BX = B * Slip;
    return std::sin(C * std::atan(BX - E * (BX - std::atan(BX))));
}

FTyreForceResult SolveTyreForces(
    const FSimConfig& Cfg,
    const FGroundHit& Hit,
    const Vec3& WheelForwardWorld,
    const Vec3& BikeUpWorld,
    const Vec3& ContactVelWorld,
    float WheelRadiusM,
    float NormalForceN,
    FWheelState& InOutWheel,
    float Dt) {
    FTyreForceResult Out{};
    if (!Hit.bHit || NormalForceN <= 1e-3f) {
        return Out;
    }

    const Vec3 N = Normalize(Hit.Normal, {0.0f, 0.0f, 1.0f});
    Vec3 TLong = WheelForwardWorld - N * Dot(WheelForwardWorld, N);
    TLong = Normalize(TLong, {1.0f, 0.0f, 0.0f});
    const Vec3 TLat = Normalize(Cross(N, TLong), {0.0f, 1.0f, 0.0f}); // Points LEFT on ground plane

    const Vec3 RelVel = ContactVelWorld - Hit.SurfaceVelocity;
    const float VLong = Dot(RelVel, TLong);
    const float VLat = Dot(RelVel, TLat);

    const float WheelSurfaceSpeed = InOutWheel.SpinRate * WheelRadiusM;
    const float DenomLong = std::max({std::fabs(VLong), std::fabs(WheelSurfaceSpeed), 0.5f});
    const float KappaRaw = Clamp((WheelSurfaceSpeed - VLong) / DenomLong, -2.0f, 2.0f);
    const float AlphaRaw = std::atan2(-VLat, std::max(std::fabs(VLong), 0.5f));

    // Slip relaxation lag for progressive breakaway feel
    const float SpeedForRelax = std::max(std::fabs(VLong), 1.0f);
    const float AlphaX = Clamp((SpeedForRelax / Cfg.Tyre.RelaxLongM) * Dt, 0.0f, 1.0f);
    const float AlphaY = Clamp((SpeedForRelax / Cfg.Tyre.RelaxLatM) * Dt, 0.0f, 1.0f);
    InOutWheel.SlipLongFiltered += (KappaRaw - InOutWheel.SlipLongFiltered) * AlphaX;
    InOutWheel.SlipLatFiltered += (AlphaRaw - InOutWheel.SlipLatFiltered) * AlphaY;

    const size_t SurfIdx = static_cast<size_t>(Hit.Surface);
    const FSurfaceConfig& Surf = Cfg.Surface(Hit.Surface);
    const float WetScale = Lerp(1.0f, Surf.WetMuScale, Clamp(Hit.Wetness, 0.0f, 1.0f));
    const float MuX = Surf.DryMuLong * WetScale * Cfg.Tyre.MuScale[SurfIdx];
    const float MuY = Surf.DryMuLat * WetScale * Cfg.Tyre.MuScale[SurfIdx];

    // Load sensitivity
    const float LoadFactor = Clamp(1.0f - Cfg.Tyre.LoadSensitivity * (NormalForceN / Cfg.Tyre.LoadRefN), 0.65f, 1.10f);
    const float FzEff = NormalForceN * LoadFactor;

    const float FxMax = std::max(1.0f, MuX * FzEff);
    const float FyMax = std::max(1.0f, MuY * FzEff);

    float Fx = FxMax * Pacejka(InOutWheel.SlipLongFiltered, 10.0f, 1.55f, 0.45f);
    float Fy = FyMax * Pacejka(InOutWheel.SlipLatFiltered, 8.5f, 1.45f, 0.35f);

    // Coordinate-free camber thrust: +1 when bike tilts LEFT toward TLat -> pushes LEFT (+TLat)
    const float SinCamber = Clamp(Dot(BikeUpWorld, TLat), -0.92f, 0.92f);
    Fy += Cfg.Tyre.CamberThrustCoeff * FyMax * SinCamber;

    // Combined-slip friction ellipse saturation
    const float Nx = Fx / FxMax;
    const float Ny = Fy / FyMax;
    const float EllipseMag = std::sqrt(Nx * Nx + Ny * Ny);
    if (EllipseMag > 1.0f) {
        const float Scale = 1.0f / EllipseMag;
        Fx *= Scale;
        Fy *= Scale;
    }

    // Rolling resistance + mud/sand sinkage drag + gentle rut-trough centering
    const float DragCoeff = Surf.RollingDrag * Cfg.Tyre.DragScale[SurfIdx] + Surf.SinkageMeters * 0.45f;
    const float FDrag = (std::fabs(VLong) > 0.05f) ? (-std::copysign(DragCoeff * NormalForceN, VLong)) : 0.0f;
    const float RutLatSlope = Hit.RutSlopeLateral + Dot(Hit.RutGradWorld, TLat);
    const float FRutLat = -RutLatSlope * NormalForceN * 0.30f;

    Out.ForceWorld = TLong * (Fx + FDrag) + TLat * (Fy + FRutLat);
    Out.TyreReactionTorqueNm = Fx * WheelRadiusM;
    Out.CombinedSlipMag = std::sqrt(
        InOutWheel.SlipLongFiltered * InOutWheel.SlipLongFiltered +
        InOutWheel.SlipLatFiltered * InOutWheel.SlipLatFiltered);
    return Out;
}

} // namespace mm::sim
