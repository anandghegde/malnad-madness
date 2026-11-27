#include "TestHarness.h"
#include "TestTerrains.h"
#include "SimConfig.h"
#include "Suspension.h"

using namespace mm::sim;
using namespace mm::test;

MM_TEST("Suspension_RisingRateAndBumpStop") {
    const FBikePhysicsConfig Bike = MakeBikePreset(EBikeClass::FourStroke250F);
    const FSuspensionEndConfig& Rear = Bike.RearSusp;

    const float F20 = ComputeSuspensionForce(Rear, 0.20f * Rear.MaxTravelM, 0.0f);
    const float F50 = ComputeSuspensionForce(Rear, 0.50f * Rear.MaxTravelM, 0.0f);
    const float F95 = ComputeSuspensionForce(Rear, 0.95f * Rear.MaxTravelM, 0.0f);

    MM_CHECK(F50 > F20 * 2.2f);  // Rising rate > linear
    MM_CHECK(F95 > F50 * 2.5f);  // Hydraulic bump-stop kicks in past 85%
}

MM_TEST("Suspension_AsymmetricCompressionAndReboundDamping") {
    const FBikePhysicsConfig Bike = MakeBikePreset(EBikeClass::FourStroke250F);
    const FSuspensionEndConfig& Front = Bike.FrontSusp;

    const float FStatic = ComputeSuspensionForce(Front, 0.15f, 0.0f);
    const float FComp = ComputeSuspensionForce(Front, 0.15f, 2.5f);
    const float FReb = ComputeSuspensionForce(Front, 0.15f, -2.5f);

    MM_CHECK(FComp > FStatic + 3000.0f);
    MM_CHECK(FReb < FStatic);
    MM_CHECK(FReb >= 0.0f); // Suspension never pulls bike down into terrain
}

MM_TEST("Suspension_HeavyVerticalDropAbsorbsWithoutPogo") {
    const FBikePhysicsConfig Bike = MakeBikePreset(EBikeClass::FourStroke250F);
    FlatTerrain Terrain{};
    FWheelState Wheel{};

    // Single-corner 1D drop representing half bike+rider mass (90 kg) hitting at -8.3 m/s
    float Z = 0.64f;
    float Vz = -8.3f;
    const float CornerMass = 90.0f;
    bool bTouched = false;
    bool bLeftGroundAfterTouch = false;
    float MaxReboundZ = 0.0f;
    float LowestZ = Z;

    for (int i = 0; i < 480; ++i) {
        const FSuspensionQueryResult Res = SolveSuspensionEnd(
            Bike.RearSusp, {0.0f, 0.0f, Z}, Quat::Identity(), {0.0f, 0.0f, Vz}, {},
            Wheel, Terrain, kSimDt);
        const float Az = (Res.NormalForceN / CornerMass) - kGravity;
        Vz += Az * kSimDt;
        Z += Vz * kSimDt;
        if (Res.bGrounded) {
            bTouched = true;
            if (Z < LowestZ) LowestZ = Z;
            if (Z > MaxReboundZ) MaxReboundZ = Z;
        } else if (bTouched) {
            bLeftGroundAfterTouch = true;
        }
    }

    MM_CHECK(bTouched);
    MM_CHECK(!bLeftGroundAfterTouch);
    MM_CHECK(LowestZ > 0.25f); // Did not clip through floor
}
