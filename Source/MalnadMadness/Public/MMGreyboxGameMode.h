#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "MMGreyboxGameMode.generated.h"

// Phase 0 Greybox GameMode supporting 1P and 2P split-screen with free-roam tether (MPL-01, MPL-07).
UCLASS()
class MALNADMADNESS_API AMMGreyboxGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AMMGreyboxGameMode();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "SplitScreen")
	bool bEnableTwoPlayerSplitScreen = false;

	// Free-roam split-screen tether bounds (PRD MPL-07: 600-800 m to bound World Partition memory on 16 GB Macs)
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "SplitScreen")
	float TetherMaxDistanceM = 750.0f;

	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;

	UFUNCTION(BlueprintCallable, Category = "SplitScreen")
	void WarpSplitScreenGuestToLeader();
};
