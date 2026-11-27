#pragma once

#include "TerrainQuery.h"
#include <cmath>

namespace mm::test {

using namespace mm::sim;

class FlatTerrain final : public ITerrainQuery {
public:
    float HeightZ = 0.0f;
    ESurfaceType Surface = ESurfaceType::DryLaterite;
    float Wetness = 0.0f;

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 Dir = End - Start;
        if (std::fabs(Dir.Z) < 1e-6f) return Hit;
        const float T = (HeightZ - Start.Z) / Dir.Z;
        if (T >= 0.0f && T <= 1.0f) {
            Hit.bHit = true;
            Hit.Position = Start + Dir * T;
            Hit.Normal = {0.0f, 0.0f, 1.0f};
            Hit.Surface = Surface;
            Hit.Wetness = Wetness;
            Hit.Distance = T * Length(Dir);
        }
        return Hit;
    }
};

class SlopedTerrain final : public ITerrainQuery {
public:
    float PitchDownRad = 0.0f; // Positive = slopes downward as +X increases
    ESurfaceType Surface = ESurfaceType::DryLaterite;

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 Normal{std::sin(PitchDownRad), 0.0f, std::cos(PitchDownRad)};
        const Vec3 Dir = End - Start;
        const float Denom = Dot(Dir, Normal);
        if (std::fabs(Denom) < 1e-6f) return Hit;
        const float T = -Dot(Start, Normal) / Denom;
        if (T >= 0.0f && T <= 1.0f) {
            Hit.bHit = true;
            Hit.Position = Start + Dir * T;
            Hit.Normal = Normal;
            Hit.Surface = Surface;
            Hit.Distance = T * Length(Dir);
        }
        return Hit;
    }
};

// Flat run-up until X = RampStartX, smooth upward ramp to RampEndX, flat landing beyond
class JumpRampTerrain final : public ITerrainQuery {
public:
    float RampStartX = 25.0f;
    float RampEndX = 35.0f;
    float RampHeightZ = 3.0f;
    ESurfaceType Surface = ESurfaceType::DryLaterite;

    float HeightAt(float X, Vec3& OutNormal) const {
        if (X <= RampStartX || X > RampEndX) {
            OutNormal = {0.0f, 0.0f, 1.0f};
            return 0.0f;
        }
        const float U = (X - RampStartX) / (RampEndX - RampStartX);
        // Smooth quadratic kicker: z = H * u^2, dz/dx = 2*H*u / L
        const float Z = RampHeightZ * U * U;
        const float Slope = (2.0f * RampHeightZ * U) / (RampEndX - RampStartX);
        OutNormal = Normalize({-Slope, 0.0f, 1.0f});
        return Z;
    }

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 Dir = End - Start;
        const float Len = Length(Dir);
        if (Len < 1e-6f) return Hit;
        // Sample along ray to locate first crossing with z(x)
        constexpr int Steps = 16;
        float PrevDiff = 1e9f;
        for (int i = 0; i <= Steps; ++i) {
            const float T = static_cast<float>(i) / static_cast<float>(Steps);
            const Vec3 P = Start + Dir * T;
            Vec3 N{};
            const float H = HeightAt(P.X, N);
            const float Diff = P.Z - H;
            if (Diff <= 0.0f && i > 0 && PrevDiff >= 0.0f) {
                const float Alpha = PrevDiff / (PrevDiff - Diff + 1e-6f);
                const float TExact = (static_cast<float>(i - 1) + Alpha) / static_cast<float>(Steps);
                const Vec3 PHit = Start + Dir * TExact;
                HeightAt(PHit.X, Hit.Normal);
                Hit.bHit = true;
                Hit.Position = PHit;
                Hit.Surface = Surface;
                Hit.Distance = TExact * Len;
                return Hit;
            }
            if (Diff <= 0.0f && i == 0) {
                Hit.bHit = true;
                Hit.Position = {P.X, P.Y, H};
                Hit.Normal = N;
                Hit.Surface = Surface;
                Hit.Distance = 0.0f;
                return Hit;
            }
            PrevDiff = Diff;
        }
        return Hit;
    }
};

// Savu Baavi vertical wooden cylinder: centered at (0,0,z), inward normal, floor at z=0
class VerticalCylinderTerrain final : public ITerrainQuery {
public:
    float RadiusM = 6.0f;
    float HeightM = 12.0f;
    ESurfaceType Surface = ESurfaceType::Wood;

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 D = End - Start;
        const float RayLen = Length(D);
        if (RayLen < 1e-6f) return Hit;
        const float A = D.X * D.X + D.Y * D.Y;
        const float B = 2.0f * (Start.X * D.X + Start.Y * D.Y);
        const float C = Start.X * Start.X + Start.Y * Start.Y - RadiusM * RadiusM;
        float BestT = 2.0f;
        Vec3 BestPos{};
        Vec3 BestNormal{0.0f, 0.0f, 1.0f};

        if (A > 1e-8f) {
            const float Disc = B * B - 4.0f * A * C;
            if (Disc >= 0.0f) {
                const float SqrtD = std::sqrt(Disc);
                for (float T : {(-B - SqrtD) / (2.0f * A), (-B + SqrtD) / (2.0f * A)}) {
                    if (T >= 0.0f && T <= 1.0f && T < BestT) {
                        const Vec3 P = Start + D * T;
                        if (P.Z >= 0.0f && P.Z <= HeightM) {
                            BestT = T;
                            BestPos = P;
                            BestNormal = Normalize({-P.X, -P.Y, 0.0f});
                        }
                    }
                }
            }
        }
        if (BestT <= 1.0f) {
            Hit.bHit = true;
            Hit.Position = BestPos;
            Hit.Normal = BestNormal;
            Hit.Surface = Surface;
            Hit.Distance = BestT * RayLen;
        }
        return Hit;
    }
};

} // namespace mm::test
