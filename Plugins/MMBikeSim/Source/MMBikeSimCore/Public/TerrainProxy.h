#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"
#include <cstdint>
#include <vector>

namespace mm::sim {

// Deformable 10 cm texel rut grid (PHY-11, PHYSICS_SPEC §7.1).
// Stores carved rut depth in meters [0..MaxRutDepthM] and provides O(1) bilinear depth + slope gradient lookup.
class MMBIKESIMCORE_API FRutGrid {
public:
    void Init(float InOriginX, float InOriginY, float InTexelSizeM, int32_t InWidth, int32_t InHeight,
              float InMaxRutDepthM = 0.18f);

    void Clear();

    bool IsValid() const { return Width >= 2 && Height >= 2 && TexelSizeM > 1e-4f && !Depths.empty(); }

    // Carves a smooth parabolic rut trough around WorldPos (zero heap allocations).
    void CarveRut(const Vec3& WorldPos, float WheelHalfWidthM, float DepthDeltaM);

    // Carves ruts for any grounded wheels currently rolling on deformable surfaces (RutRate > 0).
    void CarveFromSimState(const FSimState& State, const FSimConfig& Cfg, float Dt);

    // Returns true if (WorldX, WorldY) falls inside the grid bounds.
    // OutGradWorld = (-dDepth/dx, -dDepth/dy, 0), pointing uphill out of the rut trough.
    bool SampleRut(float WorldX, float WorldY, float& OutDepth, Vec3& OutGradWorld) const;

    float GetOriginX() const { return OriginX; }
    float GetOriginY() const { return OriginY; }
    float GetTexelSizeM() const { return TexelSizeM; }
    int32_t GetWidth() const { return Width; }
    int32_t GetHeight() const { return Height; }
    float GetMaxRutDepthM() const { return MaxRutDepthM; }
    const std::vector<float>& GetDepthBuffer() const { return Depths; }

private:
    float OriginX = 0.0f;
    float OriginY = 0.0f;
    float TexelSizeM = 0.10f;
    float InvTexelSize = 10.0f;
    float MaxRutDepthM = 0.18f;
    int32_t Width = 0;
    int32_t Height = 0;
    std::vector<float> Depths;

    float ReadTexelClamped(int32_t X, int32_t Y) const;
};

// Cache-friendly local heightfield tile (e.g. 24 m x 24 m around each bike, ADR-03 & §7.1).
class MMBIKESIMCORE_API FHeightfieldPatch {
public:
    void Init(float InOriginX, float InOriginY, float InCellSizeM, int32_t InVertsX, int32_t InVertsY,
              ESurfaceType DefaultSurface = ESurfaceType::DryLaterite, float DefaultWetness = 0.0f);

    bool IsValid() const { return VertsX >= 2 && VertsY >= 2 && CellSizeM > 1e-4f && !Heights.empty(); }

    void SetHeight(int32_t Vx, int32_t Vy, float HeightZ);
    float GetHeight(int32_t Vx, int32_t Vy) const;
    void SetCellSurface(int32_t Cx, int32_t Cy, ESurfaceType Surface, float Wetness = 0.0f);
    void RecomputeBounds();

    // Sample exact piecewise-linear surface height, normal, surface type, and wetness at (WorldX, WorldY).
    bool SampleSurface(float WorldX, float WorldY, float& OutZ, Vec3& OutNormal,
                       ESurfaceType& OutSurface, float& OutWetness) const;

    // Intersects ray segment [Start, End] with heightfield cells via 2D DDA + exact triangle test.
    // If RutGrid is provided and valid, lowers the surface by rut depth and populates RutDepth/RutGradWorld.
    bool ProbeRay(const Vec3& Start, const Vec3& End, FGroundHit& InOutBestHit,
                  const FRutGrid* RutGrid = nullptr) const;

    float GetOriginX() const { return OriginX; }
    float GetOriginY() const { return OriginY; }
    float GetCellSizeM() const { return CellSizeM; }
    int32_t GetVertsX() const { return VertsX; }
    int32_t GetVertsY() const { return VertsY; }

private:
    float OriginX = 0.0f;
    float OriginY = 0.0f;
    float CellSizeM = 0.5f;
    float InvCellSize = 2.0f;
    int32_t VertsX = 0;
    int32_t VertsY = 0;
    float MinZ = 0.0f;
    float MaxZ = 0.0f;
    std::vector<float> Heights;
    std::vector<ESurfaceType> CellSurfaces;
    std::vector<float> CellWetness;
};

// Triangle primitive for nearby stunt geometry: ramps, Mangalore rooftops, bridges, Savu Baavi barrel, buses.
struct MMBIKESIMCORE_API FStuntTriangle {
    Vec3 V0{};
    Vec3 V1{};
    Vec3 V2{};
    Vec3 Normal{0.0f, 0.0f, 1.0f};
    Vec3 SurfaceVelocity{};
    ESurfaceType Surface = ESurfaceType::Wood;
    float Wetness = 0.0f;

    static FStuntTriangle Make(const Vec3& A, const Vec3& B, const Vec3& C,
                               ESurfaceType Surf = ESurfaceType::Wood,
                               float Wet = 0.0f,
                               const Vec3& SurfVel = {});
};

// Compact flat-array binary BVH for <= 256+ local stunt triangles with zero-allocation stack traversal.
class MMBIKESIMCORE_API FLocalStuntBVH {
public:
    void Clear();
    void Build(std::vector<FStuntTriangle> InTriangles);

    bool IsEmpty() const { return Triangles.empty(); }
    size_t GetTriangleCount() const { return Triangles.size(); }

    // Tests [Start, End] against front-facing triangles (Dot(Dir, Normal) < 0), updating InOutBestHit if closer.
    bool ProbeRay(const Vec3& Start, const Vec3& End, FGroundHit& InOutBestHit) const;

    // Geometry builders for greybox stunt props & tests
    static void AppendQuad(std::vector<FStuntTriangle>& Out,
                           const Vec3& P00, const Vec3& P10, const Vec3& P11, const Vec3& P01,
                           ESurfaceType Surface, float Wetness = 0.0f, const Vec3& SurfaceVel = {});

    static void AppendRamp(std::vector<FStuntTriangle>& Out,
                           float StartX, float EndX, float CenterY, float HalfWidthY,
                           float BaseZ, float LipZ, ESurfaceType Surface = ESurfaceType::DryLaterite);

    // Builds an inward-facing cylindrical wall (Savu Baavi Well of Death) centered at (Center.X, Center.Y).
    static void AppendInnerCylinder(std::vector<FStuntTriangle>& Out,
                                    const Vec3& BaseCenter, float RadiusM, float HeightM,
                                    int32_t Segments, ESurfaceType Surface = ESurfaceType::Wood);

private:
    struct FBVHNode {
        Vec3 BoundsMin{};
        Vec3 BoundsMax{};
        uint32_t LeftOrFirst = 0;
        uint32_t Count = 0; // >0 = leaf triangle count; 0 = internal node (children: LeftOrFirst, LeftOrFirst+1)
    };

    struct FTriPacked {
        Vec3 V0{};
        Vec3 E1{};
        Vec3 E2{};
        Vec3 Normal{};
        Vec3 SurfaceVelocity{};
        ESurfaceType Surface = ESurfaceType::Wood;
        float Wetness = 0.0f;
    };

    std::vector<FTriPacked> Triangles;
    std::vector<FBVHNode> Nodes;

    void Subdivide(uint32_t NodeIdx, std::vector<Vec3>& Centroids, std::vector<Vec3>& TriMins,
                   std::vector<Vec3>& TriMaxs, uint32_t First, uint32_t Count);
};

// Sahyadri Wall map-edge cannon-launch volume (WLD-11).
struct MMBIKESIMCORE_API FSahyadriPerimeter {
    bool bEnabled = false;
    float CenterX = 0.0f;
    float CenterY = 0.0f;
    float OuterRadiusM = 2000.0f;
    float LaunchInwardSpeedMs = 45.0f;
    float LaunchUpwardSpeedMs = 28.0f;

    bool CheckLaunch(const Vec3& WorldPos, Vec3& OutLaunchVel) const;
};

// Production lock-free local terrain proxy implementing ITerrainQuery (ADR-03).
// Combines HeightfieldPatch + optional RutGrid + LocalStuntBVH + SahyadriPerimeter with zero allocations on ProbeWheelRay.
class MMBIKESIMCORE_API FCachedTerrainProxy final : public ITerrainQuery {
public:
    FHeightfieldPatch Heightfield{};
    FRutGrid RutGrid{};
    FLocalStuntBVH StuntBVH{};
    FSahyadriPerimeter SahyadriWall{};

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float TyreRadius) const override;
    bool IsInSahyadriLaunchZone(const Vec3& WorldPos, Vec3& OutLaunchImpulseVel) const override;
};

} // namespace mm::sim
