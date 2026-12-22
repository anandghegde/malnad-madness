#include "MMTerrainProxyCache.h"
#include "MMBikeDataAssets.h"
#include "CollisionQueryParams.h"
#include "Components/PrimitiveComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "StaticMeshResources.h"

void FMMTerrainProxyCache::Reset()
{
	Proxy.Heightfield = mm::sim::FHeightfieldPatch{};
	Proxy.RutGrid = mm::sim::FRutGrid{};
	Proxy.StuntBVH.Clear();
	bInitialized = false;
}

void FMMTerrainProxyCache::ConfigureSahyadriWall(bool bEnable, const FVector& MapCenterWorldCm, float OuterRadiusM)
{
	const mm::sim::Vec3 CenterSim = mm::sim::UEPositionToSim(FromFVector(MapCenterWorldCm), SimOriginCm);
	Proxy.SahyadriWall.bEnabled = bEnable;
	Proxy.SahyadriWall.CenterX = CenterSim.X;
	Proxy.SahyadriWall.CenterY = CenterSim.Y;
	Proxy.SahyadriWall.OuterRadiusM = FMath::Max(50.0f, OuterRadiusM);
}

void FMMTerrainProxyCache::RefreshAroundBike(
	UWorld* World,
	const FVector& BikeWorldPosCm,
	const AActor* IgnoreActor,
	const UMMSurfaceMappingAsset* SurfaceMap,
	float GlobalWetness,
	bool bForceHeightfieldRebuild)
{
	if (World == nullptr)
	{
		return;
	}

	const mm::sim::Vec3 BikeSim = mm::sim::UEPositionToSim(FromFVector(BikeWorldPosCm), SimOriginCm);
	const float Dx = BikeSim.X - LastTileCenterSim.X;
	const float Dy = BikeSim.Y - LastTileCenterSim.Y;
	const bool bNeedsRebuild = !bInitialized || bForceHeightfieldRebuild ||
	                           (Dx * Dx + Dy * Dy) >= (RecenterThresholdM * RecenterThresholdM);

	if (bNeedsRebuild)
	{
		RebuildHeightfield(World, BikeSim, IgnoreActor, SurfaceMap, GlobalWetness);
		LastTileCenterSim = BikeSim;
		bInitialized = true;
	}

	RebuildStuntBVH(World, BikeWorldPosCm, IgnoreActor, SurfaceMap, GlobalWetness);
}

void FMMTerrainProxyCache::RebuildHeightfield(
	UWorld* World,
	const mm::sim::Vec3& CenterSim,
	const AActor* IgnoreActor,
	const UMMSurfaceMappingAsset* SurfaceMap,
	float GlobalWetness)
{
	const float SafeCell = FMath::Max(0.25f, CellSizeM);
	const int32 NumCells = FMath::Max(4, FMath::RoundToInt(PatchSizeM / SafeCell));
	const int32 Verts = NumCells + 1;
	const float HalfSpan = 0.5f * static_cast<float>(NumCells) * SafeCell;
	const float OriginX = FMath::FloorToFloat((CenterSim.X - HalfSpan) / SafeCell) * SafeCell;
	const float OriginY = FMath::FloorToFloat((CenterSim.Y - HalfSpan) / SafeCell) * SafeCell;

	const mm::sim::ESurfaceType DefaultSurf = SurfaceMap
		? static_cast<mm::sim::ESurfaceType>(SurfaceMap->DefaultSurface)
		: mm::sim::ESurfaceType::DryLaterite;

	Proxy.Heightfield.Init(OriginX, OriginY, SafeCell, Verts, Verts, DefaultSurf, GlobalWetness);

	// Keep RutGrid aligned to the active heightfield patch
	if (!Proxy.RutGrid.IsValid() ||
	    FMath::Abs(Proxy.RutGrid.GetOriginX() - OriginX) > RecenterThresholdM * 2.0f ||
	    FMath::Abs(Proxy.RutGrid.GetOriginY() - OriginY) > RecenterThresholdM * 2.0f)
	{
		const int32 RutRes = FMath::Clamp(FMath::RoundToInt(PatchSizeM / 0.10f), 32, 256);
		Proxy.RutGrid.Init(OriginX, OriginY, PatchSizeM / static_cast<float>(RutRes), RutRes, RutRes, 0.18f);
	}

	FCollisionQueryParams Params(SCENE_QUERY_STAT(MMTerrainHeightfieldSample), false);
	Params.bReturnPhysicalMaterial = true;
	if (IgnoreActor != nullptr)
	{
		Params.AddIgnoredActor(IgnoreActor);
	}

	const double BaseWorldZ = SimOriginCm.Z + static_cast<double>(CenterSim.Z) * mm::sim::kMetersToCm;

	for (int32 vy = 0; vy < Verts; ++vy)
	{
		const float SimY = OriginY + static_cast<float>(vy) * SafeCell;
		for (int32 vx = 0; vx < Verts; ++vx)
		{
			const float SimX = OriginX + static_cast<float>(vx) * SafeCell;
			const FVector TopUE = ToFVector(mm::sim::SimPositionToUE({SimX, SimY, 0.0f}, SimOriginCm));
			const FVector TraceStart(TopUE.X, TopUE.Y, BaseWorldZ + static_cast<double>(TraceHalfHeightCm));
			const FVector TraceEnd(TopUE.X, TopUE.Y, BaseWorldZ - static_cast<double>(TraceHalfHeightCm));

			FHitResult Hit;
			if (World->LineTraceSingleByChannel(Hit, TraceStart, TraceEnd, ECC_WorldStatic, Params))
			{
				const mm::sim::Vec3 HitSim = mm::sim::UEPositionToSim(FromFVector(Hit.ImpactPoint), SimOriginCm);
				Proxy.Heightfield.SetHeight(vx, vy, HitSim.Z);

				if (vx < NumCells && vy < NumCells)
				{
					const mm::sim::ESurfaceType Surf = SurfaceMap
						? SurfaceMap->ResolveSurface(Hit.PhysMaterial.Get())
						: DefaultSurf;
					Proxy.Heightfield.SetCellSurface(vx, vy, Surf, GlobalWetness);
				}
			}
			else
			{
				Proxy.Heightfield.SetHeight(vx, vy, CenterSim.Z - 20.0f);
			}
		}
	}

	Proxy.Heightfield.RecomputeBounds();
}

void FMMTerrainProxyCache::RebuildStuntBVH(
	UWorld* World,
	const FVector& BikeWorldPosCm,
	const AActor* IgnoreActor,
	const UMMSurfaceMappingAsset* SurfaceMap,
	float GlobalWetness)
{
	FCollisionQueryParams Params(SCENE_QUERY_STAT(MMTerrainStuntBVH), false);
	if (IgnoreActor != nullptr)
	{
		Params.AddIgnoredActor(IgnoreActor);
	}

	TArray<FOverlapResult> Overlaps;
	const FCollisionShape Sphere = FCollisionShape::MakeSphere(StuntOverlapRadiusM * static_cast<float>(mm::sim::kMetersToCm));
	World->OverlapMultiByChannel(Overlaps, BikeWorldPosCm, FQuat::Identity, ECC_WorldDynamic, Sphere, Params);
	TArray<FOverlapResult> StaticOverlaps;
	World->OverlapMultiByChannel(StaticOverlaps, BikeWorldPosCm, FQuat::Identity, ECC_WorldStatic, Sphere, Params);
	Overlaps.Append(StaticOverlaps);

	std::vector<mm::sim::FStuntTriangle> Triangles;
	Triangles.reserve(static_cast<size_t>(MaxStuntTriangles));

	TSet<const UPrimitiveComponent*> Visited;

	for (const FOverlapResult& Res : Overlaps)
	{
		if (static_cast<int32>(Triangles.size()) >= MaxStuntTriangles)
		{
			break;
		}
		const UPrimitiveComponent* Prim = Res.GetComponent();
		const AActor* Owner = Res.GetActor();
		if (Prim == nullptr || Owner == nullptr || Visited.Contains(Prim))
		{
			continue;
		}
		const bool bIsStunt = Prim->ComponentHasTag(StuntSurfaceTag) || Owner->ActorHasTag(StuntSurfaceTag);
		if (!bIsStunt)
		{
			continue;
		}
		Visited.Add(Prim);

		const FTransform CompTM = Prim->GetComponentTransform();
		const mm::sim::Vec3 SurfVelSim = mm::sim::UEVelocityToSim(FromFVector(Prim->GetComponentVelocity()));
		const UPhysicalMaterial* PhysMat = Prim->GetBodyInstance()
			? Prim->GetBodyInstance()->GetSimplePhysicalMaterial()
			: nullptr;
		const mm::sim::ESurfaceType Surf = SurfaceMap
			? SurfaceMap->ResolveSurface(PhysMat)
			: mm::sim::ESurfaceType::Wood;

		// Prefer exact mesh triangles when bAllowCPUAccess is enabled; otherwise fall back to oriented box faces.
		bool bExtractedMesh = false;
		if (const UStaticMeshComponent* SMC = Cast<UStaticMeshComponent>(Prim))
		{
			const UStaticMesh* Mesh = SMC->GetStaticMesh();
			if (Mesh != nullptr && Mesh->bAllowCPUAccess && Mesh->GetRenderData() != nullptr &&
			    Mesh->GetRenderData()->LODResources.Num() > 0)
			{
				const FStaticMeshLODResources& LOD = Mesh->GetRenderData()->LODResources[0];
				const FPositionVertexBuffer& VB = LOD.VertexBuffers.PositionVertexBuffer;
				const FIndexArrayView Indices = LOD.IndexBuffer.GetArrayView();
				const int32 NumTris = Indices.Num() / 3;

				for (int32 t = 0; t < NumTris && static_cast<int32>(Triangles.size()) < MaxStuntTriangles; ++t)
				{
					const uint32 I0 = Indices[t * 3 + 0];
					const uint32 I1 = Indices[t * 3 + 1];
					const uint32 I2 = Indices[t * 3 + 2];
					if (I0 >= VB.GetNumVertices() || I1 >= VB.GetNumVertices() || I2 >= VB.GetNumVertices())
					{
						continue;
					}
					const FVector W0 = CompTM.TransformPosition(FVector(VB.VertexPosition(I0)));
					const FVector W1 = CompTM.TransformPosition(FVector(VB.VertexPosition(I1)));
					const FVector W2 = CompTM.TransformPosition(FVector(VB.VertexPosition(I2)));

					// Mirror Y flips triangle winding; swap (V1, V2) to preserve outward front-face normal
					const mm::sim::Vec3 S0 = mm::sim::UEPositionToSim(FromFVector(W0), SimOriginCm);
					const mm::sim::Vec3 S1 = mm::sim::UEPositionToSim(FromFVector(W2), SimOriginCm);
					const mm::sim::Vec3 S2 = mm::sim::UEPositionToSim(FromFVector(W1), SimOriginCm);
					Triangles.push_back(mm::sim::FStuntTriangle::Make(S0, S1, S2, Surf, GlobalWetness, SurfVelSim));
				}
				bExtractedMesh = true;
			}
		}

		if (!bExtractedMesh && static_cast<int32>(Triangles.size()) + 10 <= MaxStuntTriangles)
		{
			const FBoxSphereBounds LocalBounds = Prim->CalcLocalBounds();
			const FVector MinL = LocalBounds.Origin - LocalBounds.BoxExtent;
			const FVector MaxL = LocalBounds.Origin + LocalBounds.BoxExtent;

			auto CornerSim = [&](double X, double Y, double Z) -> mm::sim::Vec3
			{
				const FVector W = CompTM.TransformPosition(FVector(X, Y, Z));
				return mm::sim::UEPositionToSim(FromFVector(W), SimOriginCm);
			};

			// Top face + 4 side walls of the oriented stunt box (covers greybox ramps, roofs, buses)
			const mm::sim::Vec3 T00 = CornerSim(MinL.X, MaxL.Y, MaxL.Z); // Sim (-X, -Y)
			const mm::sim::Vec3 T10 = CornerSim(MaxL.X, MaxL.Y, MaxL.Z);
			const mm::sim::Vec3 T11 = CornerSim(MaxL.X, MinL.Y, MaxL.Z);
			const mm::sim::Vec3 T01 = CornerSim(MinL.X, MinL.Y, MaxL.Z);
			mm::sim::FLocalStuntBVH::AppendQuad(Triangles, T00, T10, T11, T01, Surf, GlobalWetness, SurfVelSim);

			const mm::sim::Vec3 B00 = CornerSim(MinL.X, MaxL.Y, MinL.Z);
			const mm::sim::Vec3 B10 = CornerSim(MaxL.X, MaxL.Y, MinL.Z);
			const mm::sim::Vec3 B11 = CornerSim(MaxL.X, MinL.Y, MinL.Z);
			const mm::sim::Vec3 B01 = CornerSim(MinL.X, MinL.Y, MinL.Z);
			mm::sim::FLocalStuntBVH::AppendQuad(Triangles, B00, B10, T10, T00, Surf, GlobalWetness, SurfVelSim);
			mm::sim::FLocalStuntBVH::AppendQuad(Triangles, B10, B11, T11, T10, Surf, GlobalWetness, SurfVelSim);
			mm::sim::FLocalStuntBVH::AppendQuad(Triangles, B11, B01, T01, T11, Surf, GlobalWetness, SurfVelSim);
			mm::sim::FLocalStuntBVH::AppendQuad(Triangles, B01, B00, T00, T01, Surf, GlobalWetness, SurfVelSim);
		}
	}

	Proxy.StuntBVH.Build(std::move(Triangles));
}
