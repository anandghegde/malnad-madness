#include "MMGreyboxGameMode.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "Kismet/GameplayStatics.h"
#include "MMBikeDebugOverlay.h"
#include "MMBikeMovementComponent.h"
#include "MMBikePawn.h"

AMMGreyboxGameMode::AMMGreyboxGameMode()
{
	PrimaryActorTick.bCanEverTick = true;
	DefaultPawnClass = AMMBikePawn::StaticClass();
	HUDClass = AMMBikeDebugHUD::StaticClass();
}

void AMMGreyboxGameMode::BeginPlay()
{
	Super::BeginPlay();

	if (bEnableTwoPlayerSplitScreen && GetWorld() != nullptr)
	{
		if (UGameViewportClient* Viewport = GetWorld()->GetGameViewport())
		{
			Viewport->SetForceDisableSplitscreen(false);
		}
		if (UGameplayStatics::GetNumPlayerControllers(this) < 2)
		{
			UGameplayStatics::CreatePlayer(this, 1, true);
		}
	}
}

void AMMGreyboxGameMode::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	if (!bEnableTwoPlayerSplitScreen)
	{
		return;
	}

	const APawn* P1 = UGameplayStatics::GetPlayerPawn(this, 0);
	APawn* P2 = UGameplayStatics::GetPlayerPawn(this, 1);
	if (P1 == nullptr || P2 == nullptr)
	{
		return;
	}

	const double MaxDistCm = static_cast<double>(TetherMaxDistanceM) * 100.0;
	if (FVector::DistSquared(P1->GetActorLocation(), P2->GetActorLocation()) > MaxDistCm * MaxDistCm)
	{
		WarpSplitScreenGuestToLeader();
	}
}

void AMMGreyboxGameMode::WarpSplitScreenGuestToLeader()
{
	const APawn* P1 = UGameplayStatics::GetPlayerPawn(this, 0);
	APawn* P2 = UGameplayStatics::GetPlayerPawn(this, 1);
	if (P1 == nullptr || P2 == nullptr)
	{
		return;
	}

	const FVector SpawnOffset = -P1->GetActorForwardVector() * 450.0 + P1->GetActorRightVector() * 220.0 + FVector(0.0, 0.0, 80.0);
	const FVector TargetPos = P1->GetActorLocation() + SpawnOffset;
	const FRotator TargetRot = P1->GetActorRotation();
	if (UMMBikeMovementComponent* Move = P2->FindComponentByClass<UMMBikeMovementComponent>())
	{
		Move->TeleportBikeToWorldTransform(TargetPos, TargetRot);
	}
	else
	{
		P2->SetActorLocationAndRotation(TargetPos, TargetRot, false, nullptr, ETeleportType::TeleportPhysics);
	}
}
