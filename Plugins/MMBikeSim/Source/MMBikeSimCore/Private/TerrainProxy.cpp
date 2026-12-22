#include "TerrainProxy.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace mm::sim {

namespace {

inline float Min3(float A, float B, float C) { return std::min(A, std::min(B, C)); }
inline float Max3(float A, float B, float C) { return std::max(A, std::max(B, C)); }

// Front-facing Möller–Trumbore ray segment [Start, Start + Dir] intersection (t in [0, MaxT]).
inline bool IntersectTriangleSegment(
    const Vec3& Start,
    const Vec3& Dir,
    const Vec3& V0,
    const Vec3& E1,
    const Vec3& E2,
    const Vec3& Normal,
    float MaxT,
    float& OutT) {
    // Reject back-facing or grazing rays so wheel probes never snag underside of ramps/roofs
    if (Dot(Dir, Normal) >= -1e-5f) {
        return false;
    }
    const Vec3 P = Cross(Dir, E2);
    const float Det = Dot(E1, P);
    if (std::fabs(Det) < 1e-7f) {
        return false;
    }
    const float InvDet = 1.0f / Det;
    const Vec3 T = Start - V0;
    const float U = Dot(T, P) * InvDet;
    if (U < -1e-4f || U > 1.0001f) {
        return false;
    }
    const Vec3 Q = Cross(T, E1);
    const float V = Dot(Dir, Q) * InvDet;
    if (V < -1e-4f || (U + V) > 1.0001f) {
        return false;
    }
    const float HitT = Dot(E2, Q) * InvDet;
    if (HitT < 0.0f || HitT > MaxT) {
        return false;
    }
    OutT = HitT;
    return true;
}

inline bool IntersectAABB(
    const Vec3& Start,
    const Vec3& InvDir,
    const Vec3& BMin,
    const Vec3& BMax,
    float MaxT,
    float& OutTMin) {
    const float Tx1 = (BMin.X - Start.X) * InvDir.X;
    const float Tx2 = (BMax.X - Start.X) * InvDir.X;
    float TMin = std::min(Tx1, Tx2);
    float TMax = std::max(Tx1, Tx2);

    const float Ty1 = (BMin.Y - Start.Y) * InvDir.Y;
    const float Ty2 = (BMax.Y - Start.Y) * InvDir.Y;
    TMin = std::max(TMin, std::min(Ty1, Ty2));
    TMax = std::min(TMax, std::max(Ty1, Ty2));

    const float Tz1 = (BMin.Z - Start.Z) * InvDir.Z;
    const float Tz2 = (BMax.Z - Start.Z) * InvDir.Z;
    TMin = std::max(TMin, std::min(Tz1, Tz2));
    TMax = std::min(TMax, std::max(Tz1, Tz2));

    OutTMin = TMin;
    return (TMax >= std::max(0.0f, TMin)) && (TMin <= MaxT);
}

inline float SafeInv(float V) {
    return (std::fabs(V) > 1e-8f) ? (1.0f / V) : (V >= 0.0f ? 1e8f : -1e8f);
}

} // namespace

// ===================== FRutGrid =====================

void FRutGrid::Init(float InOriginX, float InOriginY, float InTexelSizeM,
                    int32_t InWidth, int32_t InHeight, float InMaxRutDepthM) {
    OriginX = InOriginX;
    OriginY = InOriginY;
    TexelSizeM = std::max(0.02f, InTexelSizeM);
    InvTexelSize = 1.0f / TexelSizeM;
    MaxRutDepthM = Clamp(InMaxRutDepthM, 0.01f, 0.35f);
    Width = std::max<int32_t>(2, InWidth);
    Height = std::max<int32_t>(2, InHeight);
    Depths.assign(static_cast<size_t>(Width) * static_cast<size_t>(Height), 0.0f);
}

void FRutGrid::Clear() {
    std::fill(Depths.begin(), Depths.end(), 0.0f);
}

float FRutGrid::ReadTexelClamped(int32_t X, int32_t Y) const {
    const int32_t Cx = std::clamp(X, 0, Width - 1);
    const int32_t Cy = std::clamp(Y, 0, Height - 1);
    return Depths[static_cast<size_t>(Cy) * static_cast<size_t>(Width) + static_cast<size_t>(Cx)];
}

void FRutGrid::CarveRut(const Vec3& WorldPos, float WheelHalfWidthM, float DepthDeltaM) {
    if (!IsValid() || DepthDeltaM <= 0.0f) return;

    const float Fx = (WorldPos.X - OriginX) * InvTexelSize;
    const float Fy = (WorldPos.Y - OriginY) * InvTexelSize;
    const float RadiusTex = std::max(1.0f, WheelHalfWidthM * InvTexelSize);
    const int32_t RadInt = static_cast<int32_t>(std::ceil(RadiusTex));
    const int32_t Cx = static_cast<int32_t>(std::floor(Fx));
    const int32_t Cy = static_cast<int32_t>(std::floor(Fy));

    if (Cx + RadInt < 0 || Cy + RadInt < 0 || Cx - RadInt >= Width || Cy - RadInt >= Height) {
        return;
    }

    const int32_t X0 = std::max<int32_t>(0, Cx - RadInt);
    const int32_t X1 = std::min<int32_t>(Width - 1, Cx + RadInt);
    const int32_t Y0 = std::max<int32_t>(0, Cy - RadInt);
    const int32_t Y1 = std::min<int32_t>(Height - 1, Cy + RadInt);
    const float InvRadSq = 1.0f / (RadiusTex * RadiusTex);

    for (int32_t y = Y0; y <= Y1; ++y) {
        const float Dy = static_cast<float>(y) - Fy;
        const size_t Row = static_cast<size_t>(y) * static_cast<size_t>(Width);
        for (int32_t x = X0; x <= X1; ++x) {
            const float Dx = static_cast<float>(x) - Fx;
            const float R2 = (Dx * Dx + Dy * Dy) * InvRadSq;
            if (R2 < 1.0f) {
                const float Weight = 1.0f - R2;
                float& Cell = Depths[Row + static_cast<size_t>(x)];
                Cell = std::min(MaxRutDepthM, Cell + DepthDeltaM * Weight);
            }
        }
    }
}

void FRutGrid::CarveFromSimState(const FSimState& State, const FSimConfig& Cfg, float Dt) {
    if (!IsValid() || Dt <= 0.0f) return;

    const float Speed = Length(State.LinearVel);
    if (Speed < 0.2f) return;

    auto CarveEnd = [&](const FSuspensionEndConfig& EndCfg, const FWheelState& W) {
        if (W.bGrounded == 0) return;
        const auto SurfType = static_cast<ESurfaceType>(W.LastSurfaceId);
        const FSurfaceConfig& Surf = Cfg.Surface(SurfType);
        if (Surf.RutRate <= 0.0f) return;

        const Vec3 LocalAxis{std::sin(EndCfg.RakeRad), 0.0f, -std::cos(EndCfg.RakeRad)};
        const Vec3 WorldAxis = State.Orientation.Rotate(LocalAxis);
        const Vec3 MountWorld = State.Position + State.Orientation.Rotate(EndCfg.MountLocal);
        const float RayToPatch = std::max(0.0f, EndCfg.MaxTravelM - W.Compression + EndCfg.WheelRadiusM);
        const Vec3 ContactPos = MountWorld + WorldAxis * RayToPatch;

        const float SlipBoost = 1.0f + 1.5f * std::min(1.0f, std::fabs(W.SlipLongFiltered) + std::fabs(W.SlipLatFiltered));
        const float DepthDelta = Surf.RutRate * 0.035f * SlipBoost * Clamp(Speed / 6.0f, 0.25f, 2.0f) * Dt;
        CarveRut(ContactPos, 0.12f, DepthDelta);
    };

    CarveEnd(Cfg.Bike.FrontSusp, State.FrontWheel);
    CarveEnd(Cfg.Bike.RearSusp, State.RearWheel);
}

bool FRutGrid::SampleRut(float WorldX, float WorldY, float& OutDepth, Vec3& OutGradWorld) const {
    OutDepth = 0.0f;
    OutGradWorld = {};
    if (!IsValid()) return false;

    const float Fx = (WorldX - OriginX) * InvTexelSize;
    const float Fy = (WorldY - OriginY) * InvTexelSize;
    if (Fx < 0.0f || Fy < 0.0f || Fx > static_cast<float>(Width - 1) || Fy > static_cast<float>(Height - 1)) {
        return false;
    }

    const int32_t X0 = std::min(Width - 2, static_cast<int32_t>(Fx));
    const int32_t Y0 = std::min(Height - 2, static_cast<int32_t>(Fy));
    const float Tx = Fx - static_cast<float>(X0);
    const float Ty = Fy - static_cast<float>(Y0);

    const float D00 = ReadTexelClamped(X0, Y0);
    const float D10 = ReadTexelClamped(X0 + 1, Y0);
    const float D01 = ReadTexelClamped(X0, Y0 + 1);
    const float D11 = ReadTexelClamped(X0 + 1, Y0 + 1);

    const float D0 = Lerp(D00, D10, Tx);
    const float D1 = Lerp(D01, D11, Tx);
    OutDepth = Lerp(D0, D1, Ty);

    // Central difference gradient of surface z_rut = -Depth (points uphill out of trough)
    const int32_t Xc = static_cast<int32_t>(std::lround(Fx));
    const int32_t Yc = static_cast<int32_t>(std::lround(Fy));
    const float dDepthDx = (ReadTexelClamped(Xc + 1, Yc) - ReadTexelClamped(Xc - 1, Yc)) * (0.5f * InvTexelSize);
    const float dDepthDy = (ReadTexelClamped(Xc, Yc + 1) - ReadTexelClamped(Xc, Yc - 1)) * (0.5f * InvTexelSize);
    OutGradWorld = {-dDepthDx, -dDepthDy, 0.0f};
    return true;
}

// ===================== FHeightfieldPatch =====================

void FHeightfieldPatch::Init(float InOriginX, float InOriginY, float InCellSizeM,
                             int32_t InVertsX, int32_t InVertsY,
                             ESurfaceType DefaultSurface, float DefaultWetness) {
    OriginX = InOriginX;
    OriginY = InOriginY;
    CellSizeM = std::max(0.05f, InCellSizeM);
    InvCellSize = 1.0f / CellSizeM;
    VertsX = std::max<int32_t>(2, InVertsX);
    VertsY = std::max<int32_t>(2, InVertsY);
    Heights.assign(static_cast<size_t>(VertsX) * static_cast<size_t>(VertsY), 0.0f);
    const size_t NumCells = static_cast<size_t>(VertsX - 1) * static_cast<size_t>(VertsY - 1);
    CellSurfaces.assign(NumCells, DefaultSurface);
    CellWetness.assign(NumCells, Clamp(DefaultWetness, 0.0f, 1.0f));
    MinZ = 0.0f;
    MaxZ = 0.0f;
}

void FHeightfieldPatch::SetHeight(int32_t Vx, int32_t Vy, float HeightZ) {
    if (Vx < 0 || Vy < 0 || Vx >= VertsX || Vy >= VertsY) return;
    Heights[static_cast<size_t>(Vy) * static_cast<size_t>(VertsX) + static_cast<size_t>(Vx)] = HeightZ;
    if (HeightZ < MinZ) MinZ = HeightZ;
    if (HeightZ > MaxZ) MaxZ = HeightZ;
}

float FHeightfieldPatch::GetHeight(int32_t Vx, int32_t Vy) const {
    const int32_t Cx = std::clamp(Vx, 0, VertsX - 1);
    const int32_t Cy = std::clamp(Vy, 0, VertsY - 1);
    return Heights[static_cast<size_t>(Cy) * static_cast<size_t>(VertsX) + static_cast<size_t>(Cx)];
}

void FHeightfieldPatch::SetCellSurface(int32_t Cx, int32_t Cy, ESurfaceType Surface, float Wetness) {
    if (Cx < 0 || Cy < 0 || Cx >= VertsX - 1 || Cy >= VertsY - 1) return;
    const size_t Idx = static_cast<size_t>(Cy) * static_cast<size_t>(VertsX - 1) + static_cast<size_t>(Cx);
    CellSurfaces[Idx] = Surface;
    CellWetness[Idx] = Clamp(Wetness, 0.0f, 1.0f);
}

void FHeightfieldPatch::RecomputeBounds() {
    if (Heights.empty()) {
        MinZ = 0.0f;
        MaxZ = 0.0f;
        return;
    }
    MinZ = Heights[0];
    MaxZ = Heights[0];
    for (float H : Heights) {
        if (H < MinZ) MinZ = H;
        if (H > MaxZ) MaxZ = H;
    }
}

bool FHeightfieldPatch::SampleSurface(float WorldX, float WorldY, float& OutZ, Vec3& OutNormal,
                                      ESurfaceType& OutSurface, float& OutWetness) const {
    if (!IsValid()) return false;
    const float Fx = (WorldX - OriginX) * InvCellSize;
    const float Fy = (WorldY - OriginY) * InvCellSize;
    if (Fx < 0.0f || Fy < 0.0f || Fx > static_cast<float>(VertsX - 1) || Fy > static_cast<float>(VertsY - 1)) {
        return false;
    }

    const int32_t Cx = std::min(VertsX - 2, static_cast<int32_t>(Fx));
    const int32_t Cy = std::min(VertsY - 2, static_cast<int32_t>(Fy));
    const float U = Fx - static_cast<float>(Cx);
    const float V = Fy - static_cast<float>(Cy);

    const float H00 = GetHeight(Cx, Cy);
    const float H10 = GetHeight(Cx + 1, Cy);
    const float H01 = GetHeight(Cx, Cy + 1);
    const float H11 = GetHeight(Cx + 1, Cy + 1);

    if (U + V <= 1.0f) {
        // Lower-left triangle: (0,0)-(1,0)-(0,1)
        OutZ = H00 + U * (H10 - H00) + V * (H01 - H00);
        const Vec3 E1{CellSizeM, 0.0f, H10 - H00};
        const Vec3 E2{0.0f, CellSizeM, H01 - H00};
        OutNormal = Normalize(Cross(E1, E2), {0.0f, 0.0f, 1.0f});
    } else {
        // Upper-right triangle: (1,1)-(0,1)-(1,0)
        OutZ = H11 + (1.0f - U) * (H01 - H11) + (1.0f - V) * (H10 - H11);
        const Vec3 E1{-CellSizeM, 0.0f, H01 - H11};
        const Vec3 E2{0.0f, -CellSizeM, H10 - H11};
        OutNormal = Normalize(Cross(E1, E2), {0.0f, 0.0f, 1.0f});
    }

    const size_t CellIdx = static_cast<size_t>(Cy) * static_cast<size_t>(VertsX - 1) + static_cast<size_t>(Cx);
    OutSurface = CellSurfaces[CellIdx];
    OutWetness = CellWetness[CellIdx];
    return true;
}

bool FHeightfieldPatch::ProbeRay(const Vec3& Start, const Vec3& End, FGroundHit& InOutBestHit,
                                 const FRutGrid* RutGrid) const {
    if (!IsValid()) return false;

    const Vec3 Dir = End - Start;
    const float RayLen = Length(Dir);
    if (RayLen < 1e-6f) return false;

    const float MaxRut = (RutGrid && RutGrid->IsValid()) ? RutGrid->GetMaxRutDepthM() : 0.0f;
    const Vec3 PatchMin{OriginX, OriginY, MinZ - MaxRut - 0.01f};
    const Vec3 PatchMax{
        OriginX + static_cast<float>(VertsX - 1) * CellSizeM,
        OriginY + static_cast<float>(VertsY - 1) * CellSizeM,
        MaxZ + 0.01f
    };

    const float MaxT = InOutBestHit.bHit ? std::min(1.0f, InOutBestHit.Distance / RayLen) : 1.0f;
    const Vec3 InvDir{SafeInv(Dir.X), SafeInv(Dir.Y), SafeInv(Dir.Z)};
    float BoxTMin = 0.0f;
    if (!IntersectAABB(Start, InvDir, PatchMin, PatchMax, MaxT, BoxTMin)) {
        return false;
    }

    // Clamp XY cell search window covered by the clipped ray segment [0, MaxT]
    const Vec3 EndClamped = Start + Dir * MaxT;
    const float MinX = std::min(Start.X, EndClamped.X);
    const float MaxX = std::max(Start.X, EndClamped.X);
    const float MinY = std::min(Start.Y, EndClamped.Y);
    const float MaxY = std::max(Start.Y, EndClamped.Y);

    const int32_t Cx0 = std::max<int32_t>(0, static_cast<int32_t>(std::floor((MinX - OriginX) * InvCellSize)));
    const int32_t Cx1 = std::min<int32_t>(VertsX - 2, static_cast<int32_t>(std::floor((MaxX - OriginX) * InvCellSize)));
    const int32_t Cy0 = std::max<int32_t>(0, static_cast<int32_t>(std::floor((MinY - OriginY) * InvCellSize)));
    const int32_t Cy1 = std::min<int32_t>(VertsY - 2, static_cast<int32_t>(std::floor((MaxY - OriginY) * InvCellSize)));

    if (Cx0 > Cx1 || Cy0 > Cy1) return false;

    bool bHitFound = false;
    float BestT = MaxT;
    Vec3 BestNormal{0.0f, 0.0f, 1.0f};
    ESurfaceType BestSurface = ESurfaceType::DryLaterite;
    float BestWetness = 0.0f;
    float BestRutDepth = 0.0f;
    Vec3 BestRutGrad{};

    const bool bHasRuts = (RutGrid != nullptr && RutGrid->IsValid());

    auto TryCellTri = [&](const Vec3& V0, const Vec3& V1, const Vec3& V2,
                          ESurfaceType Surf, float Wet) {
        const Vec3 E1 = V1 - V0;
        const Vec3 E2 = V2 - V0;
        const Vec3 N = Normalize(Cross(E1, E2), {0.0f, 0.0f, 1.0f});
        float T = 0.0f;
        if (!IntersectTriangleSegment(Start, Dir, V0, E1, E2, N, BestT, T)) {
            return;
        }

        float FinalT = T;
        float RutDepth = 0.0f;
        Vec3 RutGrad{};
        if (bHasRuts) {
            // Refine ray parameter onto the rut-depressed surface (2 fast fixed-point steps)
            const float DownProj = std::max(0.15f * RayLen, -Dot(Dir, N));
            for (int iter = 0; iter < 2; ++iter) {
                const Vec3 P = Start + Dir * FinalT;
                float SampleD = 0.0f;
                Vec3 SampleG{};
                if (!RutGrid->SampleRut(P.X, P.Y, SampleD, SampleG) || SampleD <= 1e-5f) {
                    RutDepth = 0.0f;
                    RutGrad = {};
                    break;
                }
                RutDepth = SampleD;
                RutGrad = SampleG;
                FinalT = T + (RutDepth * N.Z) / DownProj;
            }
            if (FinalT < 0.0f || FinalT > BestT) {
                return;
            }
        }

        BestT = FinalT;
        BestNormal = N;
        BestSurface = Surf;
        BestWetness = Wet;
        BestRutDepth = RutDepth;
        BestRutGrad = RutGrad;
        bHitFound = true;
    };

    for (int32_t cy = Cy0; cy <= Cy1; ++cy) {
        const float Y0 = OriginY + static_cast<float>(cy) * CellSizeM;
        const float Y1 = Y0 + CellSizeM;
        const size_t RowCell = static_cast<size_t>(cy) * static_cast<size_t>(VertsX - 1);
        for (int32_t cx = Cx0; cx <= Cx1; ++cx) {
            const float X0 = OriginX + static_cast<float>(cx) * CellSizeM;
            const float X1 = X0 + CellSizeM;

            const Vec3 P00{X0, Y0, GetHeight(cx, cy)};
            const Vec3 P10{X1, Y0, GetHeight(cx + 1, cy)};
            const Vec3 P01{X0, Y1, GetHeight(cx, cy + 1)};
            const Vec3 P11{X1, Y1, GetHeight(cx + 1, cy + 1)};

            const size_t CellIdx = RowCell + static_cast<size_t>(cx);
            const ESurfaceType Surf = CellSurfaces[CellIdx];
            const float Wet = CellWetness[CellIdx];

            TryCellTri(P00, P10, P01, Surf, Wet);
            TryCellTri(P11, P01, P10, Surf, Wet);
        }
    }

    if (bHitFound) {
        InOutBestHit.bHit = true;
        InOutBestHit.Position = Start + Dir * BestT;
        InOutBestHit.Normal = BestNormal;
        InOutBestHit.SurfaceVelocity = {};
        InOutBestHit.Surface = BestSurface;
        InOutBestHit.Wetness = BestWetness;
        InOutBestHit.RutDepth = BestRutDepth;
        InOutBestHit.RutSlopeLateral = 0.0f;
        InOutBestHit.RutGradWorld = BestRutGrad;
        InOutBestHit.Distance = BestT * RayLen;
        return true;
    }
    return false;
}

// ===================== FStuntTriangle & FLocalStuntBVH =====================

FStuntTriangle FStuntTriangle::Make(const Vec3& A, const Vec3& B, const Vec3& C,
                                    ESurfaceType Surf, float Wet, const Vec3& SurfVel) {
    FStuntTriangle T{};
    T.V0 = A;
    T.V1 = B;
    T.V2 = C;
    T.Normal = Normalize(Cross(B - A, C - A), {0.0f, 0.0f, 1.0f});
    T.SurfaceVelocity = SurfVel;
    T.Surface = Surf;
    T.Wetness = Clamp(Wet, 0.0f, 1.0f);
    return T;
}

void FLocalStuntBVH::Clear() {
    Triangles.clear();
    Nodes.clear();
}

void FLocalStuntBVH::Build(std::vector<FStuntTriangle> InTriangles) {
    Clear();
    if (InTriangles.empty()) return;

    const size_t N = InTriangles.size();
    Triangles.resize(N);
    std::vector<Vec3> Centroids(N);
    std::vector<Vec3> TriMins(N);
    std::vector<Vec3> TriMaxs(N);

    for (size_t i = 0; i < N; ++i) {
        const FStuntTriangle& Src = InTriangles[i];
        FTriPacked& Dst = Triangles[i];
        Dst.V0 = Src.V0;
        Dst.E1 = Src.V1 - Src.V0;
        Dst.E2 = Src.V2 - Src.V0;
        Dst.Normal = Normalize(Cross(Dst.E1, Dst.E2), Src.Normal);
        Dst.SurfaceVelocity = Src.SurfaceVelocity;
        Dst.Surface = Src.Surface;
        Dst.Wetness = Src.Wetness;

        TriMins[i] = {
            Min3(Src.V0.X, Src.V1.X, Src.V2.X),
            Min3(Src.V0.Y, Src.V1.Y, Src.V2.Y),
            Min3(Src.V0.Z, Src.V1.Z, Src.V2.Z)
        };
        TriMaxs[i] = {
            Max3(Src.V0.X, Src.V1.X, Src.V2.X),
            Max3(Src.V0.Y, Src.V1.Y, Src.V2.Y),
            Max3(Src.V0.Z, Src.V1.Z, Src.V2.Z)
        };
        Centroids[i] = (Src.V0 + Src.V1 + Src.V2) * (1.0f / 3.0f);
    }

    Nodes.reserve(N * 2);
    Nodes.emplace_back();
    Subdivide(0, Centroids, TriMins, TriMaxs, 0, static_cast<uint32_t>(N));
}

void FLocalStuntBVH::Subdivide(uint32_t NodeIdx, std::vector<Vec3>& Centroids,
                               std::vector<Vec3>& TriMins, std::vector<Vec3>& TriMaxs,
                               uint32_t First, uint32_t Count) {
    Vec3 BMin{1e30f, 1e30f, 1e30f};
    Vec3 BMax{-1e30f, -1e30f, -1e30f};
    Vec3 CMin{1e30f, 1e30f, 1e30f};
    Vec3 CMax{-1e30f, -1e30f, -1e30f};

    for (uint32_t i = First; i < First + Count; ++i) {
        BMin.X = std::min(BMin.X, TriMins[i].X);
        BMin.Y = std::min(BMin.Y, TriMins[i].Y);
        BMin.Z = std::min(BMin.Z, TriMins[i].Z);
        BMax.X = std::max(BMax.X, TriMaxs[i].X);
        BMax.Y = std::max(BMax.Y, TriMaxs[i].Y);
        BMax.Z = std::max(BMax.Z, TriMaxs[i].Z);

        CMin.X = std::min(CMin.X, Centroids[i].X);
        CMin.Y = std::min(CMin.Y, Centroids[i].Y);
        CMin.Z = std::min(CMin.Z, Centroids[i].Z);
        CMax.X = std::max(CMax.X, Centroids[i].X);
        CMax.Y = std::max(CMax.Y, Centroids[i].Y);
        CMax.Z = std::max(CMax.Z, Centroids[i].Z);
    }

    Nodes[NodeIdx].BoundsMin = BMin;
    Nodes[NodeIdx].BoundsMax = BMax;

    constexpr uint32_t kLeafMax = 4;
    if (Count <= kLeafMax) {
        Nodes[NodeIdx].LeftOrFirst = First;
        Nodes[NodeIdx].Count = Count;
        return;
    }

    const Vec3 Extent = CMax - CMin;
    int Axis = 0;
    if (Extent.Y > Extent.X) Axis = 1;
    if (Extent.Z > (Axis == 0 ? Extent.X : Extent.Y)) Axis = 2;

    auto AxisVal = [Axis](const Vec3& V) {
        return Axis == 0 ? V.X : (Axis == 1 ? V.Y : V.Z);
    };

    const float SplitPos = 0.5f * (AxisVal(CMin) + AxisVal(CMax));
    uint32_t i = First;
    uint32_t j = First + Count;
    while (i < j) {
        if (AxisVal(Centroids[i]) < SplitPos) {
            ++i;
        } else {
            --j;
            std::swap(Triangles[i], Triangles[j]);
            std::swap(Centroids[i], Centroids[j]);
            std::swap(TriMins[i], TriMins[j]);
            std::swap(TriMaxs[i], TriMaxs[j]);
        }
    }

    uint32_t LeftCount = i - First;
    if (LeftCount == 0 || LeftCount == Count) {
        LeftCount = Count / 2;
    }

    const uint32_t LeftIdx = static_cast<uint32_t>(Nodes.size());
    Nodes.emplace_back();
    Nodes.emplace_back();
    Nodes[NodeIdx].LeftOrFirst = LeftIdx;
    Nodes[NodeIdx].Count = 0;

    Subdivide(LeftIdx, Centroids, TriMins, TriMaxs, First, LeftCount);
    Subdivide(LeftIdx + 1, Centroids, TriMins, TriMaxs, First + LeftCount, Count - LeftCount);
}

bool FLocalStuntBVH::ProbeRay(const Vec3& Start, const Vec3& End, FGroundHit& InOutBestHit) const {
    if (Nodes.empty()) return false;

    const Vec3 Dir = End - Start;
    const float RayLen = Length(Dir);
    if (RayLen < 1e-6f) return false;

    const Vec3 InvDir{SafeInv(Dir.X), SafeInv(Dir.Y), SafeInv(Dir.Z)};
    float BestT = InOutBestHit.bHit ? std::min(1.0f, InOutBestHit.Distance / RayLen) : 1.0f;

    float RootTMin = 0.0f;
    if (!IntersectAABB(Start, InvDir, Nodes[0].BoundsMin, Nodes[0].BoundsMax, BestT, RootTMin)) {
        return false;
    }

    uint32_t Stack[64];
    int Top = 0;
    Stack[Top++] = 0;

    bool bHitFound = false;
    const FTriPacked* BestTri = nullptr;

    while (Top > 0) {
        const FBVHNode& Node = Nodes[Stack[--Top]];
        if (Node.Count > 0) {
            const uint32_t EndTri = Node.LeftOrFirst + Node.Count;
            for (uint32_t i = Node.LeftOrFirst; i < EndTri; ++i) {
                const FTriPacked& Tri = Triangles[i];
                float T = 0.0f;
                if (IntersectTriangleSegment(Start, Dir, Tri.V0, Tri.E1, Tri.E2, Tri.Normal, BestT, T)) {
                    BestT = T;
                    BestTri = &Tri;
                    bHitFound = true;
                }
            }
        } else {
            const uint32_t L = Node.LeftOrFirst;
            const uint32_t R = L + 1;
            float TL = 0.0f;
            float TR = 0.0f;
            const bool HitL = IntersectAABB(Start, InvDir, Nodes[L].BoundsMin, Nodes[L].BoundsMax, BestT, TL);
            const bool HitR = IntersectAABB(Start, InvDir, Nodes[R].BoundsMin, Nodes[R].BoundsMax, BestT, TR);
            if (HitL && HitR) {
                // Push farther child first so nearer child pops first
                if (TL < TR) {
                    if (Top + 2 <= 64) { Stack[Top++] = R; Stack[Top++] = L; }
                } else {
                    if (Top + 2 <= 64) { Stack[Top++] = L; Stack[Top++] = R; }
                }
            } else if (HitL) {
                if (Top < 64) Stack[Top++] = L;
            } else if (HitR) {
                if (Top < 64) Stack[Top++] = R;
            }
        }
    }

    if (bHitFound && BestTri != nullptr) {
        InOutBestHit.bHit = true;
        InOutBestHit.Position = Start + Dir * BestT;
        InOutBestHit.Normal = BestTri->Normal;
        InOutBestHit.SurfaceVelocity = BestTri->SurfaceVelocity;
        InOutBestHit.Surface = BestTri->Surface;
        InOutBestHit.Wetness = BestTri->Wetness;
        InOutBestHit.RutDepth = 0.0f;
        InOutBestHit.RutSlopeLateral = 0.0f;
        InOutBestHit.RutGradWorld = {};
        InOutBestHit.Distance = BestT * RayLen;
        return true;
    }
    return false;
}

void FLocalStuntBVH::AppendQuad(std::vector<FStuntTriangle>& Out,
                                const Vec3& P00, const Vec3& P10, const Vec3& P11, const Vec3& P01,
                                ESurfaceType Surface, float Wetness, const Vec3& SurfaceVel) {
    Out.push_back(FStuntTriangle::Make(P00, P10, P11, Surface, Wetness, SurfaceVel));
    Out.push_back(FStuntTriangle::Make(P00, P11, P01, Surface, Wetness, SurfaceVel));
}

void FLocalStuntBVH::AppendRamp(std::vector<FStuntTriangle>& Out,
                                float StartX, float EndX, float CenterY, float HalfWidthY,
                                float BaseZ, float LipZ, ESurfaceType Surface) {
    const Vec3 P00{StartX, CenterY - HalfWidthY, BaseZ};
    const Vec3 P10{EndX,   CenterY - HalfWidthY, LipZ};
    const Vec3 P11{EndX,   CenterY + HalfWidthY, LipZ};
    const Vec3 P01{StartX, CenterY + HalfWidthY, BaseZ};
    AppendQuad(Out, P00, P10, P11, P01, Surface);
}

void FLocalStuntBVH::AppendInnerCylinder(std::vector<FStuntTriangle>& Out,
                                         const Vec3& BaseCenter, float RadiusM, float HeightM,
                                         int32_t Segments, ESurfaceType Surface) {
    const int32_t Seg = std::max<int32_t>(8, Segments);
    for (int32_t i = 0; i < Seg; ++i) {
        const float A0 = (static_cast<float>(i) / static_cast<float>(Seg)) * kTwoPi;
        const float A1 = (static_cast<float>(i + 1) / static_cast<float>(Seg)) * kTwoPi;
        const Vec3 B0{BaseCenter.X + RadiusM * std::cos(A0), BaseCenter.Y + RadiusM * std::sin(A0), BaseCenter.Z};
        const Vec3 B1{BaseCenter.X + RadiusM * std::cos(A1), BaseCenter.Y + RadiusM * std::sin(A1), BaseCenter.Z};
        const Vec3 T1{B1.X, B1.Y, BaseCenter.Z + HeightM};
        const Vec3 T0{B0.X, B0.Y, BaseCenter.Z + HeightM};
        // Winding order produces inward-facing radial normal toward cylinder axis
        AppendQuad(Out, B0, T0, T1, B1, Surface);
    }
}

// ===================== FSahyadriPerimeter & FCachedTerrainProxy =====================

bool FSahyadriPerimeter::CheckLaunch(const Vec3& WorldPos, Vec3& OutLaunchVel) const {
    if (!bEnabled) return false;
    const float Dx = WorldPos.X - CenterX;
    const float Dy = WorldPos.Y - CenterY;
    const float DistSq = Dx * Dx + Dy * Dy;
    if (DistSq < OuterRadiusM * OuterRadiusM) {
        return false;
    }
    const float Dist = std::sqrt(DistSq);
    const Vec3 InwardDir = (Dist > 1e-4f) ? Vec3{-Dx / Dist, -Dy / Dist, 0.0f} : Vec3{-1.0f, 0.0f, 0.0f};
    OutLaunchVel = InwardDir * LaunchInwardSpeedMs + Vec3{0.0f, 0.0f, LaunchUpwardSpeedMs};
    return true;
}

FGroundHit FCachedTerrainProxy::ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const {
    FGroundHit BestHit{};
    if (Heightfield.IsValid()) {
        const FRutGrid* RutPtr = RutGrid.IsValid() ? &RutGrid : nullptr;
        Heightfield.ProbeRay(Start, End, BestHit, RutPtr);
    }
    if (!StuntBVH.IsEmpty()) {
        StuntBVH.ProbeRay(Start, End, BestHit);
    }
    return BestHit;
}

bool FCachedTerrainProxy::IsInSahyadriLaunchZone(const Vec3& WorldPos, Vec3& OutLaunchImpulseVel) const {
    return SahyadriWall.CheckLaunch(WorldPos, OutLaunchImpulseVel);
}

} // namespace mm::sim
