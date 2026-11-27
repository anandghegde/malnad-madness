#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"

namespace mm::sim {

struct FTyreForceResult {
    Vec3 ForceWorld{};
    float TyreReactionTorqueNm = 0.0f; // Opposes wheel spin (+ opposes forward spin)
    float CombinedSlipMag = 0.0f;
};

FTyreForceResult SolveTyreForces(
    const FSimConfig& Cfg,
    const FGroundHit& Hit,
    const Vec3& WheelForwardWorld,
    const Vec3& BikeUpWorld,
    const Vec3& ContactVelWorld,
    float WheelRadiusM,
    float NormalForceN,
    FWheelState& InOutWheel,
    float Dt);

} // namespace mm::sim
