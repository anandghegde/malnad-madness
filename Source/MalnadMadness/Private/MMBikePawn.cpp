#include "MMBikePawn.h"
#include "Camera/CameraComponent.h"
#include "Components/InputComponent.h"
#include "Components/SceneComponent.h"
#include "GameFramework/SpringArmComponent.h"
#include "MMBikeMovementComponent.h"

AMMBikePawn::AMMBikePawn()
{
	PrimaryActorTick.bCanEverTick = true;

	BikeRoot = CreateDefaultSubobject<USceneComponent>(TEXT("BikeRoot"));
	SetRootComponent(BikeRoot);

	FrontForkPivot = CreateDefaultSubobject<USceneComponent>(TEXT("FrontForkPivot"));
	FrontForkPivot->SetupAttachment(BikeRoot);
	FrontForkPivot->SetRelativeLocation(FVector(74.0, 0.0, 5.0));

	FrontWheelRoot = CreateDefaultSubobject<USceneComponent>(TEXT("FrontWheelRoot"));
	FrontWheelRoot->SetupAttachment(FrontForkPivot);

	RearWheelRoot = CreateDefaultSubobject<USceneComponent>(TEXT("RearWheelRoot"));
	RearWheelRoot->SetupAttachment(BikeRoot);
	RearWheelRoot->SetRelativeLocation(FVector(-74.0, 0.0, 5.0));

	RiderBodyRoot = CreateDefaultSubobject<USceneComponent>(TEXT("RiderBodyRoot"));
	RiderBodyRoot->SetupAttachment(BikeRoot);
	RiderBodyRoot->SetRelativeLocation(FVector(-12.0, 0.0, 42.0));

	CameraBoom = CreateDefaultSubobject<USpringArmComponent>(TEXT("CameraBoom"));
	CameraBoom->SetupAttachment(BikeRoot);
	CameraBoom->TargetArmLength = 420.0f;
	CameraBoom->SocketOffset = FVector(0.0, 0.0, 125.0);
	CameraBoom->bUsePawnControlRotation = false;
	CameraBoom->bInheritPitch = false;
	CameraBoom->bInheritRoll = false;
	CameraBoom->bInheritYaw = true;
	CameraBoom->bEnableCameraLag = true;
	CameraBoom->CameraLagSpeed = 9.0f;
	CameraBoom->bEnableCameraRotationLag = true;
	CameraBoom->CameraRotationLagSpeed = 7.0f;
	CameraBoom->bDoCollisionTest = true;

	ChaseCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("ChaseCamera"));
	ChaseCamera->SetupAttachment(CameraBoom, USpringArmComponent::SocketName);
	ChaseCamera->FieldOfView = BaseFOVDeg;

	BikeMovement = CreateDefaultSubobject<UMMBikeMovementComponent>(TEXT("BikeMovement"));
	BikeMovement->UpdatedComponent = BikeRoot;
}

UPawnMovementComponent* AMMBikePawn::GetMovementComponent() const
{
	return BikeMovement;
}

void AMMBikePawn::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	if (PlayerInputComponent == nullptr)
	{
		return;
	}

	PlayerInputComponent->BindAxis(TEXT("SteerLean"), this, &AMMBikePawn::OnSteerLean);
	PlayerInputComponent->BindAxis(TEXT("RiderX"), this, &AMMBikePawn::OnRiderX);
	PlayerInputComponent->BindAxis(TEXT("RiderY"), this, &AMMBikePawn::OnRiderY);
	PlayerInputComponent->BindAxis(TEXT("Throttle"), this, &AMMBikePawn::OnThrottle);
	PlayerInputComponent->BindAxis(TEXT("FrontBrake"), this, &AMMBikePawn::OnFrontBrake);
	PlayerInputComponent->BindAxis(TEXT("RearBrake"), this, &AMMBikePawn::OnRearBrake);
	PlayerInputComponent->BindAxis(TEXT("Clutch"), this, &AMMBikePawn::OnClutch);

	PlayerInputComponent->BindAction(TEXT("Preload"), IE_Pressed, this, &AMMBikePawn::OnPreloadPressed);
	PlayerInputComponent->BindAction(TEXT("Preload"), IE_Released, this, &AMMBikePawn::OnPreloadReleased);
	PlayerInputComponent->BindAction(TEXT("TrickTier1"), IE_Pressed, this, &AMMBikePawn::OnTrickTier1Pressed);
	PlayerInputComponent->BindAction(TEXT("TrickTier1"), IE_Released, this, &AMMBikePawn::OnTrickTier1Released);
	PlayerInputComponent->BindAction(TEXT("TrickTier2"), IE_Pressed, this, &AMMBikePawn::OnTrickTier2Pressed);
	PlayerInputComponent->BindAction(TEXT("TrickTier2"), IE_Released, this, &AMMBikePawn::OnTrickTier2Released);
	PlayerInputComponent->BindAction(TEXT("ShiftUp"), IE_Pressed, this, &AMMBikePawn::OnShiftUp);
	PlayerInputComponent->BindAction(TEXT("ShiftDown"), IE_Pressed, this, &AMMBikePawn::OnShiftDown);
	PlayerInputComponent->BindAction(TEXT("ResetBike"), IE_Pressed, this, &AMMBikePawn::OnResetBike);
	PlayerInputComponent->BindAction(TEXT("DropSessionMarker"), IE_Pressed, this, &AMMBikePawn::OnDropSessionMarker);
	PlayerInputComponent->BindAction(TEXT("WarpSessionMarker"), IE_Pressed, this, &AMMBikePawn::OnWarpSessionMarker);
	PlayerInputComponent->BindAction(TEXT("Rewind"), IE_Pressed, this, &AMMBikePawn::OnRewindShort);
}

void AMMBikePawn::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	UpdateActiveTrickSelection();
	UpdateVisualHierarchy(DeltaTime);
}

void AMMBikePawn::OnSteerLean(float Value)
{
	if (BikeMovement) BikeMovement->CurrentInput.SteerLean = FMath::Clamp(Value, -1.0f, 1.0f);
}

void AMMBikePawn::OnRiderX(float Value)
{
	if (!BikeMovement) return;
	const float Clamped = FMath::Clamp(Value, -1.0f, 1.0f);
	if (PrevRiderX <= 0.35f && Clamped > 0.55f)
	{
		BikeMovement->CurrentInput.bPreloadFlickUp = true;
	}
	PrevRiderX = Clamped;
	BikeMovement->CurrentInput.RiderX = Clamped;
}

void AMMBikePawn::OnRiderY(float Value)
{
	if (BikeMovement) BikeMovement->CurrentInput.RiderY = FMath::Clamp(Value, -1.0f, 1.0f);
}

void AMMBikePawn::OnThrottle(float Value)
{
	if (BikeMovement) BikeMovement->CurrentInput.Throttle = FMath::Clamp(Value, 0.0f, 1.0f);
}

void AMMBikePawn::OnFrontBrake(float Value)
{
	if (BikeMovement) BikeMovement->CurrentInput.FrontBrake = FMath::Clamp(Value, 0.0f, 1.0f);
}

void AMMBikePawn::OnRearBrake(float Value)
{
	if (BikeMovement) BikeMovement->CurrentInput.RearBrake = FMath::Clamp(Value, 0.0f, 1.0f);
}

void AMMBikePawn::OnClutch(float Value)
{
	if (BikeMovement) BikeMovement->CurrentInput.Clutch = FMath::Clamp(Value, 0.0f, 1.0f);
}

void AMMBikePawn::OnPreloadPressed()
{
	if (BikeMovement) BikeMovement->CurrentInput.bPreloadButton = true;
}

void AMMBikePawn::OnPreloadReleased()
{
	if (BikeMovement) BikeMovement->CurrentInput.bPreloadButton = false;
}

void AMMBikePawn::OnTrickTier1Pressed() { bTrickModTier1Held = true; }
void AMMBikePawn::OnTrickTier1Released() { bTrickModTier1Held = false; }
void AMMBikePawn::OnTrickTier2Pressed() { bTrickModTier2Held = true; }
void AMMBikePawn::OnTrickTier2Released() { bTrickModTier2Held = false; }

void AMMBikePawn::OnShiftUp()
{
	if (BikeMovement) BikeMovement->CurrentInput.ShiftDelta = 1;
}

void AMMBikePawn::OnShiftDown()
{
	if (BikeMovement) BikeMovement->CurrentInput.ShiftDelta = -1;
}

void AMMBikePawn::OnResetBike()
{
	if (BikeMovement) BikeMovement->ResetBikeUpright();
}

void AMMBikePawn::OnDropSessionMarker()
{
	if (BikeMovement) BikeMovement->DropSessionMarker();
}

void AMMBikePawn::OnWarpSessionMarker()
{
	if (BikeMovement) BikeMovement->WarpToSessionMarker();
}

void AMMBikePawn::OnRewindShort()
{
	if (BikeMovement) BikeMovement->RewindSeconds(3.0f);
}

void AMMBikePawn::UpdateActiveTrickSelection()
{
	if (!BikeMovement) return;

	int32 SelectedTrick = 0;
	if (bTrickModTier1Held)
	{
		const float Rx = BikeMovement->CurrentInput.RiderX;
		const float Ry = BikeMovement->CurrentInput.RiderY;
		if (bTrickModTier2Held)
		{
			SelectedTrick = 5; // HuliPounce (Signature Tier-2)
		}
		else if (Rx < -0.4f)
		{
			SelectedTrick = 1; // BackflipTuck
		}
		else if (Rx > 0.4f)
		{
			SelectedTrick = 2; // Superman
		}
		else if (Ry > 0.4f)
		{
			SelectedTrick = 3; // Namaskara
		}
		else if (Ry < -0.4f)
		{
			SelectedTrick = 4; // Cordova
		}
	}

	BikeMovement->CurrentInput.RequestedTrickId = SelectedTrick;
	BikeMovement->CurrentInput.bHoldTrick = (SelectedTrick != 0);
}

void AMMBikePawn::UpdateVisualHierarchy(float DeltaTime)
{
	if (!BikeMovement) return;

	const mm::sim::FSimState& S = BikeMovement->GetCoreState();
	const mm::sim::FSimConfig& Cfg = BikeMovement->GetCoreConfig();
	const FMMBikeTelemetrySnapshot T = BikeMovement->GetTelemetrySnapshot();

	// Animate suspension travel, front steer angle, wheel spin, and rider body offset
	const float FrontTravelCm = (Cfg.Bike.FrontSusp.MaxTravelM - S.FrontWheel.Compression) * 100.0f;
	const float RearTravelCm = (Cfg.Bike.RearSusp.MaxTravelM - S.RearWheel.Compression) * 100.0f;

	if (FrontForkPivot)
	{
		FrontForkPivot->SetRelativeRotation(FRotator(0.0f, T.FrontSteerDeg, 0.0f));
	}
	if (FrontWheelRoot)
	{
		FrontWheelRoot->SetRelativeLocation(FVector(0.0, 0.0, -FrontTravelCm));
		FrontWheelRoot->AddLocalRotation(FRotator(-FMath::RadiansToDegrees(S.FrontWheel.SpinRate * DeltaTime), 0.0f, 0.0f));
	}
	if (RearWheelRoot)
	{
		RearWheelRoot->SetRelativeLocation(FVector(-Cfg.Bike.WheelbaseM * 50.0, 0.0, 5.0 - RearTravelCm));
		RearWheelRoot->AddLocalRotation(FRotator(-FMath::RadiansToDegrees(S.RearWheel.SpinRate * DeltaTime), 0.0f, 0.0f));
	}
	if (RiderBodyRoot)
	{
		const FVector NeutralCm = FMMTerrainProxyCache::ToFVector(mm::sim::SimPositionToUE(Cfg.Bike.RiderNeutralLocal));
		RiderBodyRoot->SetRelativeLocation(NeutralCm + T.RiderOffsetLocalCm);
	}

	// Velocity-based chase camera FOV (PRD §4.3)
	if (ChaseCamera)
	{
		const float SpeedAlpha = FMath::Clamp(T.SpeedKmh / 110.0f, 0.0f, 1.0f);
		const float TargetFOV = FMath::Lerp(BaseFOVDeg, MaxSpeedFOVDeg, SpeedAlpha);
		ChaseCamera->FieldOfView = FMath::FInterpTo(ChaseCamera->FieldOfView, TargetFOV, DeltaTime, 6.0f);
	}
}
