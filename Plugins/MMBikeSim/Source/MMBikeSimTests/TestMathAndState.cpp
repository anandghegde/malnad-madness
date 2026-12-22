#include "TestHarness.h"
#include "SimMath.h"
#include "SimTypes.h"
#include "SimConfig.h"
#include "SimCoordConvert.h"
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

MM_TEST("SimCoordConvert_UE5MirrorYHandednessAndLWC") {
    // 1. Position / velocity round-trip with LWC world origin offset
    const FUEVec3 OriginCm{125000.0, -480000.0, 3200.0};
    const Vec3 SimPos{12.5f, 3.25f, 1.75f};
    const FUEVec3 UEPos = SimPositionToUE(SimPos, OriginCm);
    MM_CHECK_NEAR(UEPos.X, 126250.0, 1e-3);
    MM_CHECK_NEAR(UEPos.Y, -480325.0, 1e-3); // +Y left in Sim -> -Y in UE5
    MM_CHECK_NEAR(UEPos.Z, 3375.0, 1e-3);
    const Vec3 BackPos = UEPositionToSim(UEPos, OriginCm);
    MM_CHECK_NEAR(BackPos.X, SimPos.X, 1e-4f);
    MM_CHECK_NEAR(BackPos.Y, SimPos.Y, 1e-4f);
    MM_CHECK_NEAR(BackPos.Z, SimPos.Z, 1e-4f);

    // Helper: Hamilton quaternion rotation (identical to UE5 FQuat::RotateVector)
    auto RotateUE = [](const FUEQuat& Q, const FUEVec3& V) -> FUEVec3 {
        const Quat QSim{static_cast<float>(Q.X), static_cast<float>(Q.Y),
                        static_cast<float>(Q.Z), static_cast<float>(Q.W)};
        const Vec3 R = QSim.Rotate({static_cast<float>(V.X), static_cast<float>(V.Y), static_cast<float>(V.Z)});
        return {R.X, R.Y, R.Z};
    };

    // 2. Arbitrary combined Roll + Pitch + Yaw rotation must satisfy:
    //    SimDirToUE(Q.Rotate(V)) == SimQuatToUE(Q).Rotate(SimDirToUE(V))
    const Quat QYaw = Quat::FromAxisAngle({0, 0, 1}, 0.7f);    // Turn left
    const Quat QPitch = Quat::FromAxisAngle({0, 1, 0}, -0.35f);// Nose up
    const Quat QRoll = Quat::FromAxisAngle({1, 0, 0}, 0.55f);  // Lean right
    const Quat QComb = (QYaw * QPitch * QRoll).Normalized();

    const Vec3 TestVec{0.6f, -0.5f, 0.8f};
    const FUEVec3 RotatedThenUE = SimDirectionToUE(QComb.Rotate(TestVec));
    const FUEVec3 UEThenRotated = RotateUE(SimQuatToUE(QComb), SimDirectionToUE(TestVec));
    MM_CHECK_NEAR(RotatedThenUE.X, UEThenRotated.X, 1e-4);
    MM_CHECK_NEAR(RotatedThenUE.Y, UEThenRotated.Y, 1e-4);
    MM_CHECK_NEAR(RotatedThenUE.Z, UEThenRotated.Z, 1e-4);

    // 3. Explicit physical sense check: +90 deg Yaw in Sim turns forward (+X) to LEFT (-Y in UE5)
    const FUEVec3 LeftDirUE = RotateUE(SimQuatToUE(Quat::FromAxisAngle({0, 0, 1}, kPi * 0.5f)), {1.0, 0.0, 0.0});
    MM_CHECK_NEAR(LeftDirUE.X, 0.0, 1e-4);
    MM_CHECK_NEAR(LeftDirUE.Y, -1.0, 1e-4);
    MM_CHECK_NEAR(LeftDirUE.Z, 0.0, 1e-4);

    // 4. Quaternion & angular velocity round-trip
    const Quat QBack = UEQuatToSim(SimQuatToUE(QComb));
    MM_CHECK(std::fabs(QuatDot(QBack, QComb)) > 0.999999f);
    const Vec3 Omega{1.2f, -2.5f, 0.8f};
    const Vec3 OmegaBack = UEAngVelToSim(SimAngVelToUE(Omega));
    MM_CHECK_NEAR(OmegaBack.X, Omega.X, 1e-5f);
    MM_CHECK_NEAR(OmegaBack.Y, Omega.Y, 1e-5f);
    MM_CHECK_NEAR(OmegaBack.Z, Omega.Z, 1e-5f);
}
