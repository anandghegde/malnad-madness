#include "MMBikeDebugOverlay.h"
#include "CanvasItem.h"
#include "DrawDebugHelpers.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "MMBikeMovementComponent.h"

void AMMBikeDebugHUD::DrawHUD()
{
	Super::DrawHUD();

	if (!bShowPhysicsOverlay || Canvas == nullptr || PlayerOwner == nullptr)
	{
		return;
	}

	const APawn* Pawn = PlayerOwner->GetPawn();
	if (Pawn == nullptr)
	{
		return;
	}
	const UMMBikeMovementComponent* MoveComp = Pawn->FindComponentByClass<UMMBikeMovementComponent>();
	if (MoveComp == nullptr)
	{
		return;
	}

	const FMMBikeTelemetrySnapshot T = MoveComp->GetTelemetrySnapshot();
	const float Left = 24.0f;
	const float Top = 24.0f;

	// Background telemetry card
	FCanvasTileItem Panel(FVector2D(Left - 10.0f, Top - 10.0f), FVector2D(320.0f, 240.0f), FLinearColor(0.03f, 0.04f, 0.06f, 0.72f));
	Panel.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Panel);

	UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
	const FString Header = FString::Printf(
		TEXT("MMBikeSim 240Hz | %.1f km/h | G%d | %.0f RPM %s"),
		T.SpeedKmh, T.CurrentGear, T.EngineRPM,
		T.bBailed ? TEXT("[BAILED]") : (T.bWallRiding ? TEXT("[WALL-RIDE]") : TEXT("")));
	DrawText(Header, FLinearColor::White, Left, Top, Font);

	// RPM + Front/Rear Suspension bars (red above 85% bump-stop zone)
	const float RpmNorm = FMath::Clamp(T.EngineRPM / FMath::Max(1000.0f, T.RedlineRPM), 0.0f, 1.0f);
	DrawBar(Left, Top + 24.0f, 290.0f, 14.0f, RpmNorm, FLinearColor(0.95f, 0.55f, 0.12f, 1.0f), TEXT("RPM"));

	const FLinearColor FrontCol = (T.FrontCompressionNorm > 0.85f) ? FLinearColor::Red : FLinearColor(0.20f, 0.80f, 0.95f, 1.0f);
	const FLinearColor RearCol = (T.RearCompressionNorm > 0.85f) ? FLinearColor::Red : FLinearColor(0.25f, 0.90f, 0.45f, 1.0f);
	DrawBar(Left, Top + 46.0f, 290.0f, 14.0f, T.FrontCompressionNorm, FrontCol,
	        FString::Printf(TEXT("Front Fork %.0f%%%s"), T.FrontCompressionNorm * 100.0f, T.FrontCompressionNorm > 0.85f ? TEXT(" [BUMP-STOP]") : TEXT("")));
	DrawBar(Left, Top + 68.0f, 290.0f, 14.0f, T.RearCompressionNorm, RearCol,
	        FString::Printf(TEXT("Rear Shock %.0f%%%s"), T.RearCompressionNorm * 100.0f, T.RearCompressionNorm > 0.85f ? TEXT(" [BUMP-STOP]") : TEXT("")));

	// Preload & Gaali Flow meter
	DrawBar(Left, Top + 90.0f, 290.0f, 12.0f, T.PreloadCharge, FLinearColor(0.95f, 0.88f, 0.20f, 1.0f), TEXT("Pre-load Pop"));
	DrawBar(Left, Top + 110.0f, 290.0f, 14.0f, T.GaaliMeter / 100.0f,
	        T.bFullGaali ? FLinearColor(1.0f, 0.25f, 0.10f, 1.0f) : FLinearColor(0.65f, 0.35f, 0.95f, 1.0f),
	        T.bFullGaali ? TEXT("FULL GAALI! (2x FLOW)") : FString::Printf(TEXT("Gaali Meter %.0f%%"), T.GaaliMeter));

	// Front & Rear tyre slip / friction-ellipse circles
	DrawSlipCircle(Left + 70.0f, Top + 182.0f, 40.0f, T.FrontSlipLong, T.FrontSlipLat, TEXT("Front Tyre"));
	DrawSlipCircle(Left + 215.0f, Top + 182.0f, 40.0f, T.RearSlipLong, T.RearSlipLat, TEXT("Rear Tyre"));

	// Combo & Kannada callout banner (top-center)
	const float CenterX = Canvas->ClipX * 0.5f;
	const FString ScoreLine = FString::Printf(TEXT("SCORE: %d"), T.TotalBankedScore);
	DrawText(ScoreLine, FLinearColor::White, CenterX - 60.0f, Top, Font);

	if (T.ProjectedComboScore > 0)
	{
		const FString ComboLine = FString::Printf(
			TEXT("COMBO: +%d (%dx)  %s"),
			T.ProjectedComboScore, T.ComboMultiplier, *T.ActiveCalloutText);
		DrawText(ComboLine, T.bFullGaali ? FLinearColor(1.0f, 0.45f, 0.10f, 1.0f) : FLinearColor(1.0f, 0.90f, 0.20f, 1.0f),
		         CenterX - 110.0f, Top + 22.0f, Font);
	}

	if (bDrawWorldGizmos)
	{
		DrawWorldTelemetryGizmos(MoveComp);
	}
}

void AMMBikeDebugHUD::DrawBar(float X, float Y, float W, float H, float Fill01, const FLinearColor& FillColor, const FString& Label)
{
	FCanvasTileItem Bg(FVector2D(X, Y), FVector2D(W, H), FLinearColor(0.14f, 0.16f, 0.20f, 0.9f));
	Canvas->DrawItem(Bg);

	const float Clamped = FMath::Clamp(Fill01, 0.0f, 1.0f);
	if (Clamped > 0.001f)
	{
		FCanvasTileItem Fg(FVector2D(X, Y), FVector2D(W * Clamped, H), FillColor);
		Canvas->DrawItem(Fg);
	}

	UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
	DrawText(Label, FLinearColor::White, X + 4.0f, Y - 1.0f, Font);
}

void AMMBikeDebugHUD::DrawSlipCircle(float CenterX, float CenterY, float Radius, float SlipLong, float SlipLat, const FString& Label)
{
	constexpr int32 Segs = 24;
	const FLinearColor RingColor(0.45f, 0.50f, 0.58f, 0.9f);
	for (int32 i = 0; i < Segs; ++i)
	{
		const float A0 = (static_cast<float>(i) / static_cast<float>(Segs)) * UE_TWO_PI;
		const float A1 = (static_cast<float>(i + 1) / static_cast<float>(Segs)) * UE_TWO_PI;
		FCanvasLineItem Line(
			FVector2D(CenterX + Radius * FMath::Cos(A0), CenterY + Radius * FMath::Sin(A0)),
			FVector2D(CenterX + Radius * FMath::Cos(A1), CenterY + Radius * FMath::Sin(A1)));
		Line.SetColor(RingColor);
		Canvas->DrawItem(Line);
	}

	// Normalized slip vector inside circle (peak grip around 0.25 slip)
	const float Nx = FMath::Clamp(SlipLat / 0.35f, -1.0f, 1.0f);
	const float Ny = FMath::Clamp(-SlipLong / 0.35f, -1.0f, 1.0f);
	const FVector2D DotPos(CenterX + Nx * Radius, CenterY + Ny * Radius);
	const bool bSaturated = (Nx * Nx + Ny * Ny) > 0.75f;

	FCanvasLineItem VecLine(FVector2D(CenterX, CenterY), DotPos);
	VecLine.SetColor(bSaturated ? FLinearColor::Red : FLinearColor::Green);
	Canvas->DrawItem(VecLine);

	UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
	DrawText(Label, FLinearColor::White, CenterX - 30.0f, CenterY + Radius + 2.0f, Font);
}

void AMMBikeDebugHUD::DrawWorldTelemetryGizmos(const UMMBikeMovementComponent* MoveComp)
{
	UWorld* World = GetWorld();
	const AActor* Owner = MoveComp->GetOwner();
	if (World == nullptr || Owner == nullptr)
	{
		return;
	}

	const mm::sim::FSimState& S = MoveComp->GetCoreState();
	const mm::sim::FSimConfig& Cfg = MoveComp->GetCoreConfig();
	const mm::sim::Vec3 RiderWorldSim = S.Position + S.Orientation.Rotate(Cfg.Bike.RiderNeutralLocal + S.RiderOffset);
	const FVector BikePosUE = Owner->GetActorLocation();
	const FVector RiderPosUE = FMMTerrainProxyCache::ToFVector(
		mm::sim::SimPositionToUE(RiderWorldSim, MoveComp->GetTerrainCache().GetSimOriginCm()));

	DrawDebugSphere(World, BikePosUE, 12.0f, 8, FColor::Cyan, false, -1.0f, 0, 1.5f);
	DrawDebugSphere(World, RiderPosUE, 14.0f, 8, FColor::Yellow, false, -1.0f, 0, 1.5f);
	DrawDebugLine(World, BikePosUE, RiderPosUE, FColor::Yellow, false, -1.0f, 0, 1.5f);

	const mm::sim::FSessionMarker& Marker = MoveComp->GetSessionMarker();
	if (Marker.bValid)
	{
		const FVector MarkerUE = FMMTerrainProxyCache::ToFVector(
			mm::sim::SimPositionToUE(Marker.Position, MoveComp->GetTerrainCache().GetSimOriginCm()));
		DrawDebugLine(World, MarkerUE, MarkerUE + FVector(0.0, 0.0, 220.0), FColor::Emerald, false, -1.0f, 0, 2.5f);
	}
}
