#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "SessionTools.h"
#include "SimConfig.h"
#include "StuntSystem.h"
#include "MMBikeDataAssets.generated.h"

class UPhysicalMaterial;

UENUM(BlueprintType)
enum class EMMBikeClass : uint8
{
	Retro2TScrambler = 0 UMETA(DisplayName = "Retro 2T Scrambler (Starter)"),
	TwoStroke125         UMETA(DisplayName = "125cc 2-Stroke"),
	TwoStroke250         UMETA(DisplayName = "250cc 2-Stroke"),
	FourStroke250F       UMETA(DisplayName = "250F 4-Stroke"),
	FourStroke450F       UMETA(DisplayName = "450F 4-Stroke"),
	FreestyleSpec        UMETA(DisplayName = "Freestyle Spec")
};

UENUM(BlueprintType)
enum class EMMTyreCompound : uint8
{
	HardPack = 0  UMETA(DisplayName = "Hard-Pack"),
	Intermediate  UMETA(DisplayName = "Intermediate"),
	SoftMudPaddle UMETA(DisplayName = "Soft / Mud Paddle"),
	StreetStunt   UMETA(DisplayName = "Street / Stunt")
};

UENUM(BlueprintType)
enum class EMMControlPreset : uint8
{
	Arcade = 0 UMETA(DisplayName = "Arcade (One-Stick + Assists)"),
	Pro        UMETA(DisplayName = "Pro (Two-Stick Rhythm)")
};

UENUM(BlueprintType)
enum class EMMSurfaceType : uint8
{
	DryLaterite = 0,
	WetLaterite,
	Loam,
	Sand,
	MudDeep,
	Gravel,
	RockDry,
	Grass,
	Tarmac,
	Wood,
	ShallowWater,
	FloodedSpillway,
	MangaloreTile
};

UENUM(BlueprintType)
enum class EMMLandingGrade : uint8
{
	None = 0,
	Perfect,
	Good,
	SketchySave,
	Bail
};

UENUM(BlueprintType)
enum class EMMCalloutTier : uint8
{
	None = 0,
	Chennagide,
	Bombaat,
	Sakkath,
	Dhool,
	MalnadMadness
};

USTRUCT(BlueprintType)
struct MMBIKESIMUE_API FMMBikeUpgradeLoadout
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Powertrain", meta = (ClampMin = "0", ClampMax = "3"))
	int32 EngineStage = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Chassis")
	bool bTitaniumSubframe = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Freestyle")
	bool bFMXSeatCutouts = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Freestyle")
	bool bFreestyleShockValving = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Freestyle")
	bool bStuntHandBrakeKit = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gearing", meta = (ClampMin = "11", ClampMax = "16"))
	int32 FrontSprocketTeeth = 13;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Gearing", meta = (ClampMin = "42", ClampMax = "56"))
	int32 RearSprocketTeeth = 48;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0", ClampMax = "20"))
	int32 FrontCompClicks = 10;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0", ClampMax = "20"))
	int32 FrontReboundClicks = 10;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0", ClampMax = "20"))
	int32 RearCompClicks = 10;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0", ClampMax = "20"))
	int32 RearReboundClicks = 10;

	mm::sim::FBikeUpgradeLoadout ToCoreLoadout() const;
};

USTRUCT(BlueprintType)
struct MMBIKESIMUE_API FMMAssistOverrides
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists")
	bool bUseOverrides = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists")
	bool bOneStickRider = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists")
	bool bAutoClutch = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists")
	bool bAutoShift = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists")
	bool bArcadePreloadButton = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float StabilityAssist = 0.15f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float TractionControl = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float LandingAssist = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Assists", meta = (ClampMin = "1.0", ClampMax = "18.0"))
	float WheelieBandDeg = 4.0f;
};

// Designer-tunable Bike DataAsset baked directly into POD mm::sim::FSimConfig (PHY-15).
UCLASS(BlueprintType)
class MMBIKESIMUE_API UMMBikeConfigAsset : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Bike")
	EMMBikeClass BikeClass = EMMBikeClass::Retro2TScrambler;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Bike")
	EMMTyreCompound TyreCompound = EMMTyreCompound::Intermediate;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Bike")
	FMMBikeUpgradeLoadout Upgrades;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Assists")
	FMMAssistOverrides AssistOverrides;

	mm::sim::FSimConfig BakeSimConfig(EMMControlPreset ControlPreset) const;
};

// Maps UE5 PhysicalMaterials on Landscape/StaticMeshes to Malnad Madness physics surfaces (PHY-10).
UCLASS(BlueprintType)
class MMBIKESIMUE_API UMMSurfaceMappingAsset : public UDataAsset
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Surfaces")
	EMMSurfaceType DefaultSurface = EMMSurfaceType::DryLaterite;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Surfaces")
	TMap<TObjectPtr<UPhysicalMaterial>, EMMSurfaceType> PhysicalMaterialMap;

	mm::sim::ESurfaceType ResolveSurface(const UPhysicalMaterial* PhysMat) const;
};
