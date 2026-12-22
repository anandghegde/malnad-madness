#pragma once

#include "CoreMinimal.h"
#include "SimCoordConvert.h"
#include "TerrainProxy.h"

class AActor;
class UWorld;
class UMMSurfaceMappingAsset;

// Per-frame UE5-to-MMBikeSimCore local collision cache (ADR-03, PHYSICS_SPEC §7.1):
// Extracts a 24 m x 24 m heightfield patch, preserves a 10 cm RutGrid, and packs up to 256 local
// stunt triangles (ramps, roofs, bridges, moving buses, Savu Baavi barrel) into FCachedTerrainProxy
// so 240 Hz substeps and 25-tick network rollbacks never touch UE5 Chaos scene locks.
class MMBIKESIMUE_API FMMTerrainProxyCache
{
public:
	float PatchSizeM = 24.0f;
	float CellSizeM = 1.0f;
	float RecenterThresholdM = 4.0f;
	float TraceHalfHeightCm = 4000.0f;
	float StuntOverlapRadiusM = 14.0f;
	int32 MaxStuntTriangles = 256;
	FName StuntSurfaceTag = FName(TEXT("MMStuntSurface"));

	void Reset();

	void ConfigureSahyadriWall(bool bEnable, const FVector& MapCenterWorldCm, float OuterRadiusM);

	// Refreshes the cached heightfield (when bike moves past RecenterThresholdM) and nearby dynamic/static stunt BVH.
	void RefreshAroundBike(
		UWorld* World,
		const FVector& BikeWorldPosCm,
		const AActor* IgnoreActor,
		const UMMSurfaceMappingAsset* SurfaceMap,
		float GlobalWetness = 0.0f,
		bool bForceHeightfieldRebuild = false);

	const mm::sim::FCachedTerrainProxy& GetProxy() const { return Proxy; }
	mm::sim::FCachedTerrainProxy& GetMutableProxy() { return Proxy; }

	const mm::sim::FUEVec3& GetSimOriginCm() const { return SimOriginCm; }
	void SetSimOriginCm(const FVector& InOriginCm) { SimOriginCm = {InOriginCm.X, InOriginCm.Y, InOriginCm.Z}; }

	static FVector ToFVector(const mm::sim::FUEVec3& V) { return FVector(V.X, V.Y, V.Z); }
	static FQuat ToFQuat(const mm::sim::FUEQuat& Q) { return FQuat(Q.X, Q.Y, Q.Z, Q.W); }
	static mm::sim::FUEVec3 FromFVector(const FVector& V) { return {V.X, V.Y, V.Z}; }
	static mm::sim::FUEQuat FromFQuat(const FQuat& Q) { return {Q.X, Q.Y, Q.Z, Q.W}; }

private:
	mm::sim::FCachedTerrainProxy Proxy{};
	mm::sim::FUEVec3 SimOriginCm{};
	mm::sim::Vec3 LastTileCenterSim{};
	bool bInitialized = false;

	void RebuildHeightfield(
		UWorld* World,
		const mm::sim::Vec3& CenterSim,
		const AActor* IgnoreActor,
		const UMMSurfaceMappingAsset* SurfaceMap,
		float GlobalWetness);

	void RebuildStuntBVH(
		UWorld* World,
		const FVector& BikeWorldPosCm,
		const AActor* IgnoreActor,
		const UMMSurfaceMappingAsset* SurfaceMap,
		float GlobalWetness);
};
