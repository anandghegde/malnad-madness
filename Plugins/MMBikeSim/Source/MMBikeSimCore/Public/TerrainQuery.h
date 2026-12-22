#pragma once

#include "SimTypes.h"

namespace mm::sim {

struct FGroundHit {
    Vec3 Position{};
    Vec3 Normal{0.0f, 0.0f, 1.0f};
    Vec3 SurfaceVelocity{};
    ESurfaceType Surface = ESurfaceType::DryLaterite;
    float Wetness = 0.0f;
    float RutDepth = 0.0f;
    float RutSlopeLateral = 0.0f;
    Vec3 RutGradWorld{};       // (-dRutDepth/dx, -dRutDepth/dy, 0) for heading-independent rut centering
    float Distance = 0.0f;
    bool bHit = false;
};

class ITerrainQuery {
public:
    virtual ~ITerrainQuery() = default;
    virtual FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float TyreRadius) const = 0;
    virtual bool IsInSahyadriLaunchZone(const Vec3& WorldPos, Vec3& OutLaunchImpulseVel) const {
        (void)WorldPos;
        (void)OutLaunchImpulseVel;
        return false;
    }
};

} // namespace mm::sim
