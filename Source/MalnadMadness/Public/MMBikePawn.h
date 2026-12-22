#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "MMBikePawn.generated.h"

class UCameraComponent;
class UMMBikeMovementComponent;
class USceneComponent;
class USpringArmComponent;

// Playable Phase 0 greybox bike + rider pawn wired to UMMBikeMovementComponent (240 Hz).
UCLASS()
class MALNADMADNESS_API AMMBikePawn : public APawn
{
	GENERATED_BODY()

public:
	AMMBikePawn();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bike")
	TObjectPtr<USceneComponent> BikeRoot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bike")
	TObjectPtr<USceneComponent> FrontForkPivot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bike")
	TObjectPtr<USceneComponent> FrontWheelRoot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bike")
	TObjectPtr<USceneComponent> RearWheelRoot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Bike")
	TObjectPtr<USceneComponent> RiderBodyRoot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Camera")
	TObjectPtr<USpringArmComponent> CameraBoom;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Camera")
	TObjectPtr<UCameraComponent> ChaseCamera;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Movement")
	TObjectPtr<UMMBikeMovementComponent> BikeMovement;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	float BaseFOVDeg = 90.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
	float MaxSpeedFOVDeg = 108.0f;

	virtual void Tick(float DeltaTime) override;
	virtual void SetupPlayerInputComponent(class UInputComponent* PlayerInputComponent) override;
	virtual UPawnMovementComponent* GetMovementComponent() const override;

private:
	bool bTrickModTier1Held = false;
	bool bTrickModTier2Held = false;
	float PrevRiderX = 0.0f;

	void OnSteerLean(float Value);
	void OnRiderX(float Value);
	void OnRiderY(float Value);
	void OnThrottle(float Value);
	void OnFrontBrake(float Value);
	void OnRearBrake(float Value);
	void OnClutch(float Value);

	void OnPreloadPressed();
	void OnPreloadReleased();
	void OnTrickTier1Pressed();
	void OnTrickTier1Released();
	void OnTrickTier2Pressed();
	void OnTrickTier2Released();
	void OnShiftUp();
	void OnShiftDown();
	void OnResetBike();
	void OnDropSessionMarker();
	void OnWarpSessionMarker();
	void OnRewindShort();

	void UpdateActiveTrickSelection();
	void UpdateVisualHierarchy(float DeltaTime);
};
