#include "TestHarness.h"
#include "SimMath.h"
#include "SimTypes.h"
#include "SimConfig.h"
#include <type_traits>

using namespace mm::sim;

MM_TEST("SimState_POD_And_SizeBudget") {
    static_assert(std::is_trivially_copyable_v<FWheelState>);
    static_assert(std::is_trivially_copyable_v<FSimState>);
    static_assert(sizeof(FSimState) <= 320);
    MM_CHECK(sizeof(FSimState) <= 320);
    FSimState S{};
    MM_CHECK_NEAR(S.Orientation.W, 1.0f, 1e-6f);
}

MM_TEST("SimMath_QuatRotateAndParallelAxis") {
    // +90 deg yaw (+Z) maps +X forward to +Y left (right-handed Z-up)
    const Quat Q = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, kPi * 0.5f);
    const Vec3 V = Q.Rotate({1.0f, 0.0f, 0.0f});
    MM_CHECK_NEAR(V.X, 0.0f, 1e-5f);
    MM_CHECK_NEAR(V.Y, 1.0f, 1e-5f);
    MM_CHECK_NEAR(V.Z, 0.0f, 1e-5f);

    const Mat3 I = Mat3::Diagonal({10.0f, 20.0f, 30.0f});
    const Mat3 Shifted = AddParallelAxisInertia(I, 50.0f, {0.0f, 0.0f, 1.0f});
    // Offset along Z adds m*z^2 to Ixx and Iyy, 0 to Izz
    MM_CHECK_NEAR(Shifted.M[0][0], 60.0f, 1e-4f);
    MM_CHECK_NEAR(Shifted.M[1][1], 70.0f, 1e-4f);
    MM_CHECK_NEAR(Shifted.M[2][2], 30.0f, 1e-4f);

    const Vec3 Sol = Shifted.Inverse().Mul({60.0f, 70.0f, 30.0f});
    MM_CHECK_NEAR(Sol.X, 1.0f, 1e-4f);
    MM_CHECK_NEAR(Sol.Y, 1.0f, 1e-4f);
    MM_CHECK_NEAR(Sol.Z, 1.0f, 1e-4f);
}

MM_TEST("SimPresets_AllClassesSurfacesAndTricks") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::Retro2TScrambler, EControlPreset::Pro);
    MM_CHECK_NEAR(Cfg.Bike.DryMassKg, 122.0f, 1e-3f);
    MM_CHECK(Cfg.Surfaces.size() == static_cast<size_t>(ESurfaceType::Count));
    MM_CHECK(Cfg.Surface(ESurfaceType::DryLaterite).DryMuLong > Cfg.Surface(ESurfaceType::MudDeep).DryMuLong);
    MM_CHECK(Cfg.Surface(ESurfaceType::Wood).DryMuLat > 0.8f);

    const FBikePhysicsConfig B250F = MakeBikePreset(EBikeClass::FourStroke250F);
    const FBikePhysicsConfig B125 = MakeBikePreset(EBikeClass::TwoStroke125);
    const FBikePhysicsConfig BFMX = MakeBikePreset(EBikeClass::FreestyleSpec);
    MM_CHECK(B125.DryMassKg < B250F.DryMassKg);
    MM_CHECK(B250F.EngineBrakingScale > B125.EngineBrakingScale * 2.0f);
    MM_CHECK(BFMX.TrickRecoveryScale > 1.2f);
}
