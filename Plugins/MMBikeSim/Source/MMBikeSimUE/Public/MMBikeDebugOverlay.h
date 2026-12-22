#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "MMBikeDebugOverlay.generated.h"

class UMMBikeMovementComponent;

// Phase 0 live telemetry & tuning debug HUD (PHY-15, PHYSICS_SPEC §9.2):
// Draws suspension travel bars (with bump-stop indicator), front/rear tyre slip circles,
// speed/gear/RPM, combo + Kannada hype callout + Gaali meter, and 3D CoM/Rider/Marker gizmos.
UCLASS()
class MMBIKESIMUE_API AMMBikeDebugHUD : public AHUD
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Debug")
	bool bShowPhysicsOverlay = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Debug")
	bool bDrawWorldGizmos = true;

	virtual void DrawHUD() override;

private:
	void DrawBar(float X, float Y, float W, float H, float Fill01, const FLinearColor& FillColor, const FString& Label);
	void DrawSlipCircle(float CenterX, float CenterY, float Radius, float SlipLong, float SlipLat, const FString& Label);
	void DrawWorldTelemetryGizmos(const UMMBikeMovementComponent* MoveComp);
};
