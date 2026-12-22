#include "MMBikeMovementComponent.h"
#include "GameFramework/Actor.h"
#include "SimCoordConvert.h"

mm::sim::FSimInput FMMBikeInputState::ToCoreInput() const
{
	mm::sim::FSimInput Out{};
	Out.SteerLean = SteerLean;
	Out.RiderX = RiderX;
	Out.RiderY = RiderY;
	Out.Throttle = Throttle;
	Out.FrontBrake = FrontBrake;
	Out.RearBrake = RearBrake;
	Out.Clutch = Clutch;
	Out.RequestedTrickId = static_cast<uint16_t>(FMath::Clamp(RequestedTrickId, 0, 65535));
	Out.ShiftDelta = static_cast<int8_t>(FMath::Clamp(ShiftDelta, -1, 1));
	Out.bPreloadButton = bPreloadButton ? 1 : 0;
	Out.bPreloadFlickUp = bPreloadFlickUp ? 1 : 0;
	Out.bHoldTrick = bHoldTrick ? 1 : 0;
	return Out;
}

UMMBikeMovementComponent::UMMBikeMovementComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void UMMBikeMovementComponent::BeginPlay()
{
	Super::BeginPlay();

	ScoringConfig = mm::sim::StuntSystem::MakeDefaultScoringConfig();
	RebuildConfigFromAsset();

	if (const AActor* Owner = GetOwner())
	{
		TerrainCache.SetSimOriginCm(Owner->GetActorLocation());
		TerrainCache.ConfigureSahyadriWall(bEnableSahyadriWall, MapCenterWorldCm, SahyadriRadiusM);
		SyncSimStateFromActorTransform();
		TerrainCache.RefreshAroundBike(GetWorld(), Owner->GetActorLocation(), Owner, SurfaceMappingAsset, GlobalWetness, true);
		SessionMarker = mm::sim::DropSessionMarker(CurState);
	}
}

void UMMBikeMovementComponent::RebuildConfigFromAsset()
{
	if (BikeConfigAsset != nullptr)
	{
		SimConfig = BikeConfigAsset->BakeSimConfig(ControlPreset);
	}
	else
	{
		SimConfig = mm::sim::MakeDefaultSimConfig(
			mm::sim::EBikeClass::Retro2TScrambler,
			static_cast<mm::sim::EControlPreset>(ControlPreset));
	}
}

void UMMBikeMovementComponent::SyncSimStateFromActorTransform()
{
	const AActor* Owner = GetOwner();
	if (Owner == nullptr)
	{
		return;
	}
	const mm::sim::Vec3 PosSim = mm::sim::UEPositionToSim(
		FMMTerrainProxyCache::FromFVector(Owner->GetActorLocation()),
		TerrainCache.GetSimOriginCm());
	const mm::sim::Quat RotSim = mm::sim::UEQuatToSim(
		FMMTerrainProxyCache::FromFQuat(Owner->GetActorQuat()));

	CurState = mm::sim::BikeSimulator::MakeInitialState(PosSim, RotSim, SimConfig);
	if (bSimPureMode)
	{
		CurState.Flags |= mm::sim::StateFlag::SimPure;
	}
	PrevState = CurState;
	VisualErrorOffsetCm = FVector::ZeroVector;
	VisualErrorQuat = FQuat::Identity;
}

void UMMBikeMovementComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	AActor* Owner = GetOwner();
	if (Owner == nullptr || UpdatedComponent == nullptr)
	{
		return;
	}

	if (bSimPureMode)
	{
		CurState.Flags |= mm::sim::StateFlag::SimPure;
	}
	else
	{
		CurState.Flags &= ~mm::sim::StateFlag::SimPure;
	}

	// Refresh cached local heightfield + BVH once per render frame (ADR-03)
	TerrainCache.RefreshAroundBike(GetWorld(), Owner->GetActorLocation(), Owner, SurfaceMappingAsset, GlobalWetness);

	// Clamp frame dt to 50 ms (max 12 substeps per PHYSICS_SPEC §3)
	const float ClampedDt = FMath::Min(DeltaTime, 0.05f);
	AccumulatorSec += ClampedDt;

	const mm::sim::FSimInput CoreInput = CurrentInput.ToCoreInput();
	// One-shot pulse inputs consume on first substep
	CurrentInput.ShiftDelta = 0;
	CurrentInput.bPreloadFlickUp = false;

	int32 Substeps = 0;
	constexpr int32 kMaxSubsteps = 12;
	while (AccumulatorSec >= mm::sim::kSimDt && Substeps < kMaxSubsteps)
	{
		PrevState = CurState;
		RollbackBuffer.Push(CurState, CoreInput);
		RewindBuffer.Record(CurState);

		const mm::sim::FSimStepEvents SimEv = mm::sim::BikeSimulator::Step(
			CurState, CoreInput, SimConfig, TerrainCache.GetProxy(), mm::sim::kSimDt);

		TerrainCache.GetMutableProxy().RutGrid.CarveFromSimState(CurState, SimConfig, mm::sim::kSimDt);

		const mm::sim::FStuntStepEvents StuntEv = mm::sim::StuntSystem::Step(
			ComboState, CurState, SimEv, SimConfig, ScoringConfig, mm::sim::kSimDt);

		SessionTimeSec += mm::sim::kSimDt;
		GhostTrack.RecordSample(SessionTimeSec, CurState);

		// Dispatch Blueprint/UI events
		if (SimEv.LandingGrade != mm::sim::ELandingGrade::None)
		{
			OnLandingGraded.Broadcast(static_cast<EMMLandingGrade>(SimEv.LandingGrade), SimEv.PeakLandingImpulseN);
		}
		if (SimEv.bBailedThisStep)
		{
			OnBailed.Broadcast();
		}
		if (SimEv.bSahyadriLaunched)
		{
			OnSahyadriLaunched.Broadcast();
		}
		if (StuntEv.bComboBanked)
		{
			OnComboBanked.Broadcast(StuntEv.BankedScoreDelta, static_cast<EMMCalloutTier>(StuntEv.CalloutTier));
		}
		if (StuntEv.bFullGaaliTriggered)
		{
			OnFullGaaliChanged.Broadcast(true);
		}
		else if (StuntEv.bFullGaaliEnded)
		{
			OnFullGaaliChanged.Broadcast(false);
		}

		AccumulatorSec -= mm::sim::kSimDt;
		++Substeps;
	}

	const float Alpha = FMath::Clamp(AccumulatorSec / mm::sim::kSimDt, 0.0f, 1.0f);
	ApplyInterpolatedTransformToActor(Alpha, DeltaTime);
}

void UMMBikeMovementComponent::ApplyInterpolatedTransformToActor(float Alpha, float RenderDt)
{
	const FVector PrevPosUE = FMMTerrainProxyCache::ToFVector(
		mm::sim::SimPositionToUE(PrevState.Position, TerrainCache.GetSimOriginCm()));
	const FVector CurPosUE = FMMTerrainProxyCache::ToFVector(
		mm::sim::SimPositionToUE(CurState.Position, TerrainCache.GetSimOriginCm()));
	const FQuat PrevQuatUE = FMMTerrainProxyCache::ToFQuat(mm::sim::SimQuatToUE(PrevState.Orientation));
	const FQuat CurQuatUE = FMMTerrainProxyCache::ToFQuat(mm::sim::SimQuatToUE(CurState.Orientation));

	// Exponential decay of residual server-reconciliation visual smoothing error (tau ~ 0.08 s)
	const float Decay = (VisualSmoothTauSec > 1e-3f) ? FMath::Exp(-RenderDt / VisualSmoothTauSec) : 0.0f;
	VisualErrorOffsetCm *= Decay;
	VisualErrorQuat = FQuat::Slerp(FQuat::Identity, VisualErrorQuat, Decay).GetNormalized();

	const FVector TargetPosUE = FMath::Lerp(PrevPosUE, CurPosUE, Alpha) + VisualErrorOffsetCm;
	const FQuat TargetQuatUE = (VisualErrorQuat * FQuat::Slerp(PrevQuatUE, CurQuatUE, Alpha)).GetNormalized();

	UpdatedComponent->SetWorldLocationAndRotation(TargetPosUE, TargetQuatUE, false, nullptr, ETeleportType::TeleportPhysics);
	Velocity = FMMTerrainProxyCache::ToFVector(mm::sim::SimVelocityToUE(CurState.LinearVel));
}

void UMMBikeMovementComponent::ReconcileFromAuthoritativeState(const mm::sim::FSimState& AuthoritativeState)
{
	const FVector OldPosUE = FMMTerrainProxyCache::ToFVector(
		mm::sim::SimPositionToUE(CurState.Position, TerrainCache.GetSimOriginCm()));
	const FQuat OldQuatUE = FMMTerrainProxyCache::ToFQuat(mm::sim::SimQuatToUE(CurState.Orientation));

	CurState = RollbackBuffer.Reconcile(AuthoritativeState, SimConfig, TerrainCache.GetProxy(), mm::sim::kSimDt);
	PrevState = CurState;

	const FVector NewPosUE = FMMTerrainProxyCache::ToFVector(
		mm::sim::SimPositionToUE(CurState.Position, TerrainCache.GetSimOriginCm()));
	const FQuat NewQuatUE = FMMTerrainProxyCache::ToFQuat(mm::sim::SimQuatToUE(CurState.Orientation));

	const FVector PosErr = OldPosUE - NewPosUE;
	if (PosErr.Size() > SnapErrorThresholdCm)
	{
		VisualErrorOffsetCm = FVector::ZeroVector;
		VisualErrorQuat = FQuat::Identity;
	}
	else
	{
		VisualErrorOffsetCm += PosErr;
		VisualErrorQuat = (OldQuatUE * NewQuatUE.Inverse() * VisualErrorQuat).GetNormalized();
	}
}

void UMMBikeMovementComponent::ResetBikeUpright(float LiftCm)
{
	mm::sim::FSessionMarker Local = mm::sim::DropSessionMarker(CurState);
	CurState = mm::sim::WarpToSessionMarker(Local, SimConfig, LiftCm * static_cast<float>(mm::sim::kCmToMeters));
	PrevState = CurState;
	ComboState = mm::sim::FComboState{};
	VisualErrorOffsetCm = FVector::ZeroVector;
	VisualErrorQuat = FQuat::Identity;
	ApplyInterpolatedTransformToActor(1.0f, 0.0f);
}

void UMMBikeMovementComponent::TeleportBikeToWorldTransform(const FVector& WorldPosCm, const FRotator& WorldRot)
{
	AActor* Owner = GetOwner();
	if (Owner == nullptr)
	{
		return;
	}
	Owner->SetActorLocationAndRotation(WorldPosCm, WorldRot, false, nullptr, ETeleportType::TeleportPhysics);
	SyncSimStateFromActorTransform();
	ComboState = mm::sim::FComboState{};
	TerrainCache.RefreshAroundBike(GetWorld(), WorldPosCm, Owner, SurfaceMappingAsset, GlobalWetness, true);
}

void UMMBikeMovementComponent::DropSessionMarker()
{
	SessionMarker = mm::sim::DropSessionMarker(CurState);
}

bool UMMBikeMovementComponent::WarpToSessionMarker()
{
	if (!SessionMarker.bValid)
	{
		return false;
	}
	CurState = mm::sim::WarpToSessionMarker(SessionMarker, SimConfig, 0.55f);
	PrevState = CurState;
	ComboState = mm::sim::FComboState{};
	VisualErrorOffsetCm = FVector::ZeroVector;
	VisualErrorQuat = FQuat::Identity;
	ApplyInterpolatedTransformToActor(1.0f, 0.0f);
	if (AActor* Owner = GetOwner())
	{
		TerrainCache.RefreshAroundBike(GetWorld(), Owner->GetActorLocation(), Owner, SurfaceMappingAsset, GlobalWetness, true);
	}
	return true;
}

FString UMMBikeMovementComponent::ExportLineCode() const
{
	char Code[7]{};
	if (!mm::sim::EncodeLineCode(SessionMarker, Code))
	{
		return FString();
	}
	return FString(ANSI_TO_TCHAR(Code));
}

bool UMMBikeMovementComponent::ImportLineCode(const FString& LineCode)
{
	mm::sim::FSessionMarker Decoded{};
	if (!mm::sim::DecodeLineCode(TCHAR_TO_ANSI(*LineCode), Decoded))
	{
		return false;
	}
	// Preserve current height until terrain cache probes ground at imported XY
	Decoded.Position.Z = CurState.Position.Z;
	SessionMarker = Decoded;
	return WarpToSessionMarker();
}

bool UMMBikeMovementComponent::RewindSeconds(float SecondsAgo)
{
	mm::sim::FSimState Rewound{};
	if (!RewindBuffer.RewindBySeconds(SecondsAgo, Rewound))
	{
		return false;
	}
	CurState = Rewound;
	PrevState = Rewound;
	VisualErrorOffsetCm = FVector::ZeroVector;
	VisualErrorQuat = FQuat::Identity;
	ApplyInterpolatedTransformToActor(1.0f, 0.0f);
	return true;
}

FMMBikeTelemetrySnapshot UMMBikeMovementComponent::GetTelemetrySnapshot() const
{
	FMMBikeTelemetrySnapshot Out{};
	Out.SpeedKmh = mm::sim::Length(CurState.LinearVel) * 3.6f;
	Out.EngineRPM = CurState.EngineRPM;
	Out.RedlineRPM = SimConfig.Bike.RedlineRPM;
	Out.CurrentGear = static_cast<int32>(CurState.CurrentGear);
	Out.FrontCompressionNorm = (SimConfig.Bike.FrontSusp.MaxTravelM > 1e-4f)
		? FMath::Clamp(CurState.FrontWheel.Compression / SimConfig.Bike.FrontSusp.MaxTravelM, 0.0f, 1.0f)
		: 0.0f;
	Out.RearCompressionNorm = (SimConfig.Bike.RearSusp.MaxTravelM > 1e-4f)
		? FMath::Clamp(CurState.RearWheel.Compression / SimConfig.Bike.RearSusp.MaxTravelM, 0.0f, 1.0f)
		: 0.0f;
	Out.FrontSlipLong = CurState.FrontWheel.SlipLongFiltered;
	Out.FrontSlipLat = CurState.FrontWheel.SlipLatFiltered;
	Out.RearSlipLong = CurState.RearWheel.SlipLongFiltered;
	Out.RearSlipLat = CurState.RearWheel.SlipLatFiltered;
	Out.bFrontGrounded = (CurState.FrontWheel.bGrounded != 0);
	Out.bRearGrounded = (CurState.RearWheel.bGrounded != 0);
	Out.bBailed = ((CurState.Flags & mm::sim::StateFlag::Bailed) != 0);
	Out.bFullGaali = ((CurState.Flags & mm::sim::StateFlag::FullGaali) != 0);
	Out.bWallRiding = ((CurState.Flags & mm::sim::StateFlag::WallRiding) != 0);
	Out.AirTimeSec = CurState.AirTime;
	Out.PreloadCharge = CurState.PreloadCharge;
	Out.GaaliMeter = ComboState.GaaliMeter;
	Out.TotalBankedScore = ComboState.TotalBankedScore;
	Out.ProjectedComboScore = mm::sim::StuntSystem::ComputeProjectedComboScore(ComboState, ScoringConfig);
	Out.ComboMultiplier = ComboState.ComboMultiplier;
	Out.ActiveCalloutTier = static_cast<EMMCalloutTier>(ComboState.HighestTierThisCombo);
	Out.ActiveCalloutText = ANSI_TO_TCHAR(mm::sim::StuntSystem::GetCalloutText(ComboState.HighestTierThisCombo));
	Out.RiderOffsetLocalCm = FMMTerrainProxyCache::ToFVector(mm::sim::SimPositionToUE(CurState.RiderOffset));
	Out.FrontSteerDeg = FMath::RadiansToDegrees(-CurState.FrontWheel.SteerAngle);
	return Out;
}
