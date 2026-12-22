#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PawnMovementComponent.h"
#include "BikeSimulator.h"
#include "MMBikeDataAssets.h"
#include "MMTerrainProxyCache.h"
#include "SessionTools.h"
#include "StuntSystem.h"
#include "MMBikeMovementComponent.generated.h"

USTRUCT(BlueprintType)
struct MMBIKESIMUE_API FMMBikeInputState
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float SteerLean = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float RiderX = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float RiderY = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float Throttle = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float FrontBrake = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float RearBrake = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	float Clutch = 0.0f;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	int32 RequestedTrickId = 0;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	int32 ShiftDelta = 0;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	bool bPreloadButton = false;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	bool bPreloadFlickUp = false;

	UPROPERTY(BlueprintReadWrite, Category = "Input")
	bool bHoldTrick = false;

	mm::sim::FSimInput ToCoreInput() const;
};

USTRUCT(BlueprintType)
struct MMBIKESIMUE_API FMMBikeTelemetrySnapshot
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float SpeedKmh = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float EngineRPM = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RedlineRPM = 12000.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 CurrentGear = 1;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float FrontCompressionNorm = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RearCompressionNorm = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float FrontSlipLong = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float FrontSlipLat = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RearSlipLong = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RearSlipLat = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bFrontGrounded = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bRearGrounded = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bBailed = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bFullGaali = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bWallRiding = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float AirTimeSec = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float PreloadCharge = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float GaaliMeter = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 TotalBankedScore = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 ProjectedComboScore = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 ComboMultiplier = 1;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	EMMCalloutTier ActiveCalloutTier = EMMCalloutTier::None;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString ActiveCalloutText;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector RiderOffsetLocalCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float FrontSteerDeg = 0.0f;
};

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FMMOnLandingGraded, EMMLandingGrade, Grade, float, PeakImpulseN);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FMMOnComboBanked, int32, BankedPoints, EMMCalloutTier, Tier);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FMMOnFullGaaliChanged, bool, bActive);
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FMMOnBikeSimpleEvent);

// Fixed 240 Hz UE5 movement bridge around MMBikeSimCore (PHY-01, ADR-03, §7.2).
UCLASS(ClassGroup = (Physics), meta = (BlueprintSpawnableComponent))
class MMBIKESIMUE_API UMMBikeMovementComponent : public UPawnMovementComponent
{
	GENERATED_BODY()

public:
	UMMBikeMovementComponent();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Config")
	TObjectPtr<UMMBikeConfigAsset> BikeConfigAsset;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Config")
	TObjectPtr<UMMSurfaceMappingAsset> SurfaceMappingAsset;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Config")
	EMMControlPreset ControlPreset = EMMControlPreset::Arcade;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Config")
	bool bSimPureMode = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Weather", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float GlobalWetness = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Netcode")
	float VisualSmoothTauSec = 0.08f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|Netcode")
	float SnapErrorThresholdCm = 250.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|World")
	bool bEnableSahyadriWall = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|World")
	FVector MapCenterWorldCm = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "MMBikeSim|World")
	float SahyadriRadiusM = 2000.0f;

	UPROPERTY(BlueprintReadWrite, Category = "MMBikeSim|Input")
	FMMBikeInputState CurrentInput;

	UPROPERTY(BlueprintAssignable, Category = "MMBikeSim|Events")
	FMMOnLandingGraded OnLandingGraded;

	UPROPERTY(BlueprintAssignable, Category = "MMBikeSim|Events")
	FMMOnComboBanked OnComboBanked;

	UPROPERTY(BlueprintAssignable, Category = "MMBikeSim|Events")
	FMMOnFullGaaliChanged OnFullGaaliChanged;

	UPROPERTY(BlueprintAssignable, Category = "MMBikeSim|Events")
	FMMOnBikeSimpleEvent OnBailed;

	UPROPERTY(BlueprintAssignable, Category = "MMBikeSim|Events")
	FMMOnBikeSimpleEvent OnSahyadriLaunched;

	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Config")
	void RebuildConfigFromAsset();

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Controls")
	void ResetBikeUpright(float LiftCm = 65.0f);

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Controls")
	void TeleportBikeToWorldTransform(const FVector& WorldPosCm, const FRotator& WorldRot);

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Session")
	void DropSessionMarker();

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Session")
	bool WarpToSessionMarker();

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Session")
	FString ExportLineCode() const;

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Session")
	bool ImportLineCode(const FString& LineCode);

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Session")
	bool RewindSeconds(float SecondsAgo);

	UFUNCTION(BlueprintCallable, Category = "MMBikeSim|Telemetry")
	FMMBikeTelemetrySnapshot GetTelemetrySnapshot() const;

	// Server reconciliation hook: replays buffered inputs from AuthoritativeState and smoothly blends residual error.
	void ReconcileFromAuthoritativeState(const mm::sim::FSimState& AuthoritativeState);

	const mm::sim::FSimState& GetCoreState() const { return CurState; }
	const mm::sim::FSimConfig& GetCoreConfig() const { return SimConfig; }
	const mm::sim::FComboState& GetComboState() const { return ComboState; }
	const mm::sim::FSessionMarker& GetSessionMarker() const { return SessionMarker; }
	const FMMTerrainProxyCache& GetTerrainCache() const { return TerrainCache; }

private:
	mm::sim::FSimConfig SimConfig{};
	mm::sim::FStuntScoringConfig ScoringConfig{};
	mm::sim::FSimState PrevState{};
	mm::sim::FSimState CurState{};
	mm::sim::FComboState ComboState{};
	mm::sim::FRollbackBuffer<128> RollbackBuffer{};
	mm::sim::FRewindBuffer<450> RewindBuffer{};
	mm::sim::FSessionMarker SessionMarker{};
	mm::sim::FGhostTrack GhostTrack{};
	FMMTerrainProxyCache TerrainCache{};

	float AccumulatorSec = 0.0f;
	float SessionTimeSec = 0.0f;
	FVector VisualErrorOffsetCm = FVector::ZeroVector;
	FQuat VisualErrorQuat = FQuat::Identity;

	void SyncSimStateFromActorTransform();
	void ApplyInterpolatedTransformToActor(float Alpha, float RenderDt);
};
