#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"

namespace mm::sim {

struct FSuspensionQueryResult {
    FGroundHit Hit{};
    Vec3 ContactPointWorld{};
    Vec3 HubPosWorld{};
    float NormalForceN = 0.0f;
    float CompressionM = 0.0f;
    float CompressionVelMs = 0.0f;
    bool bGrounded = false;
    bool bBottomedOut = false;
};

float ComputeSuspensionForce(const FSuspensionEndConfig& Cfg, float CompressionM, float CompressionVelMs);

FSuspensionQueryResult SolveSuspensionEnd(
    const FSuspensionEndConfig& Cfg,
    const Vec3& ChassisPos,
    const Quat& ChassisOrient,
    const Vec3& ChassisLinVel,
    const Vec3& ChassisAngVel,
    FWheelState& InOutWheel,
    const ITerrainQuery& Terrain,
    float Dt);

} // namespace mm::sim
