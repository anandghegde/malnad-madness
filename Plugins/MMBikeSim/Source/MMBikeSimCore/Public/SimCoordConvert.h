#pragma once

#include "SimMath.h"

namespace mm::sim {

// Coordinate-frame boundary conversions between MMBikeSimCore and Unreal Engine 5 (PHYSICS_SPEC §3):
//   MMBikeSimCore: Right-handed, Z-up (+X fwd, +Y left, +Z up), SI meters.
//   Unreal Engine: Left-handed,  Z-up (+X fwd, +Y right, +Z up), centimeters (1 m = 100 cm).
//
// Reflection M = diag(1, -1, 1) has det(M) = -1:
//   - Polar vectors (position, velocity, force, normal): (X, -Y, Z)
//   - Axial vectors (angular velocity, torque) & Hamilton quaternions: (-X, +Y, -Z, +W)
struct FUEVec3 {
    double X = 0.0;
    double Y = 0.0;
    double Z = 0.0;
};

struct FUEQuat {
    double X = 0.0;
    double Y = 0.0;
    double Z = 0.0;
    double W = 1.0;
};

inline constexpr double kMetersToCm = 100.0;
inline constexpr double kCmToMeters = 0.01;

inline FUEVec3 SimPositionToUE(const Vec3& SimPosM, const FUEVec3& OriginWorldCm = {}) {
    return {
        OriginWorldCm.X + static_cast<double>(SimPosM.X) * kMetersToCm,
        OriginWorldCm.Y - static_cast<double>(SimPosM.Y) * kMetersToCm,
        OriginWorldCm.Z + static_cast<double>(SimPosM.Z) * kMetersToCm
    };
}

inline Vec3 UEPositionToSim(const FUEVec3& UEPosCm, const FUEVec3& OriginWorldCm = {}) {
    return {
        static_cast<float>((UEPosCm.X - OriginWorldCm.X) * kCmToMeters),
        static_cast<float>(-(UEPosCm.Y - OriginWorldCm.Y) * kCmToMeters),
        static_cast<float>((UEPosCm.Z - OriginWorldCm.Z) * kCmToMeters)
    };
}

inline FUEVec3 SimVelocityToUE(const Vec3& SimVelMs) {
    return {
        static_cast<double>(SimVelMs.X) * kMetersToCm,
        -static_cast<double>(SimVelMs.Y) * kMetersToCm,
        static_cast<double>(SimVelMs.Z) * kMetersToCm
    };
}

inline Vec3 UEVelocityToSim(const FUEVec3& UEVelCms) {
    return {
        static_cast<float>(UEVelCms.X * kCmToMeters),
        static_cast<float>(-UEVelCms.Y * kCmToMeters),
        static_cast<float>(UEVelCms.Z * kCmToMeters)
    };
}

inline FUEVec3 SimDirectionToUE(const Vec3& SimDir) {
    return {static_cast<double>(SimDir.X), -static_cast<double>(SimDir.Y), static_cast<double>(SimDir.Z)};
}

inline Vec3 UEDirectionToSim(const FUEVec3& UEDir) {
    return {static_cast<float>(UEDir.X), static_cast<float>(-UEDir.Y), static_cast<float>(UEDir.Z)};
}

inline FUEVec3 SimAngVelToUE(const Vec3& SimOmegaRadS) {
    return {-static_cast<double>(SimOmegaRadS.X), static_cast<double>(SimOmegaRadS.Y), -static_cast<double>(SimOmegaRadS.Z)};
}

inline Vec3 UEAngVelToSim(const FUEVec3& UEOmegaRadS) {
    return {static_cast<float>(-UEOmegaRadS.X), static_cast<float>(UEOmegaRadS.Y), static_cast<float>(-UEOmegaRadS.Z)};
}

inline FUEQuat SimQuatToUE(const Quat& Q) {
    const Quat N = Q.Normalized();
    return {
        -static_cast<double>(N.X),
        static_cast<double>(N.Y),
        -static_cast<double>(N.Z),
        static_cast<double>(N.W)
    };
}

inline Quat UEQuatToSim(const FUEQuat& Q) {
    return Quat{
        static_cast<float>(-Q.X),
        static_cast<float>(Q.Y),
        static_cast<float>(-Q.Z),
        static_cast<float>(Q.W)
    }.Normalized();
}

} // namespace mm::sim
