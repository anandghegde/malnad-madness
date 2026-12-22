#include "MMBikeDataAssets.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

mm::sim::FBikeUpgradeLoadout FMMBikeUpgradeLoadout::ToCoreLoadout() const
{
	mm::sim::FBikeUpgradeLoadout Out{};
	Out.EngineStage = static_cast<uint8_t>(FMath::Clamp(EngineStage, 0, 3));
	Out.bTitaniumSubframe = bTitaniumSubframe;
	Out.bFMXSeatCutouts = bFMXSeatCutouts;
	Out.bFreestyleShockValving = bFreestyleShockValving;
	Out.bStuntHandBrakeKit = bStuntHandBrakeKit;
	Out.FrontSprocketTeeth = static_cast<uint8_t>(FMath::Clamp(FrontSprocketTeeth, 11, 16));
	Out.RearSprocketTeeth = static_cast<uint8_t>(FMath::Clamp(RearSprocketTeeth, 42, 56));
	Out.FrontCompClicks = static_cast<int8_t>(FMath::Clamp(FrontCompClicks, 0, 20));
	Out.FrontReboundClicks = static_cast<int8_t>(FMath::Clamp(FrontReboundClicks, 0, 20));
	Out.RearCompClicks = static_cast<int8_t>(FMath::Clamp(RearCompClicks, 0, 20));
	Out.RearReboundClicks = static_cast<int8_t>(FMath::Clamp(RearReboundClicks, 0, 20));
	return Out;
}

mm::sim::FSimConfig UMMBikeConfigAsset::BakeSimConfig(EMMControlPreset ControlPreset) const
{
	const auto CoreClass = static_cast<mm::sim::EBikeClass>(BikeClass);
	const auto CorePreset = static_cast<mm::sim::EControlPreset>(ControlPreset);
	const auto CoreTyre = static_cast<mm::sim::ETyreCompound>(TyreCompound);

	mm::sim::FSimConfig Cfg = mm::sim::MakeDefaultSimConfig(CoreClass, CorePreset, CoreTyre);
	Cfg.Bike = mm::sim::BakeUpgradedBikeConfig(Cfg.Bike, Upgrades.ToCoreLoadout());

	if (AssistOverrides.bUseOverrides)
	{
		Cfg.Assists.bOneStickRider = AssistOverrides.bOneStickRider;
		Cfg.Assists.bAutoClutch = AssistOverrides.bAutoClutch;
		Cfg.Assists.bAutoShift = AssistOverrides.bAutoShift;
		Cfg.Assists.bArcadePreloadButton = AssistOverrides.bArcadePreloadButton;
		Cfg.Assists.StabilityAssist = FMath::Clamp(AssistOverrides.StabilityAssist, 0.0f, 1.0f);
		Cfg.Assists.TractionControl = FMath::Clamp(AssistOverrides.TractionControl, 0.0f, 1.0f);
		Cfg.Assists.LandingAssist = FMath::Clamp(AssistOverrides.LandingAssist, 0.0f, 1.0f);
		Cfg.Assists.WheelieBandDeg = FMath::Clamp(AssistOverrides.WheelieBandDeg, 1.0f, 18.0f);
	}
	return Cfg;
}

mm::sim::ESurfaceType UMMSurfaceMappingAsset::ResolveSurface(const UPhysicalMaterial* PhysMat) const
{
	if (PhysMat != nullptr)
	{
		if (const EMMSurfaceType* Found = PhysicalMaterialMap.Find(PhysMat))
		{
			return static_cast<mm::sim::ESurfaceType>(*Found);
		}
	}
	return static_cast<mm::sim::ESurfaceType>(DefaultSurface);
}
