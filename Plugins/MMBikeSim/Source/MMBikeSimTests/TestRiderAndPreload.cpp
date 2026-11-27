#include "TestHarness.h"
#include "SimConfig.h"
#include "RiderBody.h"

using namespace mm::sim;

MM_TEST("RiderBody_BackflipTuckReducesPitchInertiaAndSupermanIncreasesIt") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);

    FSimState Neutral{};
    FSimInput InNeutral{};
    const FRiderStepResult RNeutral = StepRiderBody(Cfg, Neutral, InNeutral, false, kSimDt);

    // Hold BackflipTuck (id=1) until full phase
    FSimState Tucked{};
    FSimInput InTuck{};
    InTuck.RequestedTrickId = 1;
    InTuck.bHoldTrick = 1;
    FRiderStepResult RTuck{};
    for (int i = 0; i < 80; ++i) {
        RTuck = StepRiderBody(Cfg, Tucked, InTuck, false, kSimDt);
    }
    MM_CHECK(RTuck.EffectiveInertiaLocal.M[1][1] < RNeutral.EffectiveInertiaLocal.M[1][1] * 0.90f);

    // Hold Superman (id=2) until full phase -> larger pitch inertia + feet un-gripped
    FSimState Super{};
    FSimInput InSuper{};
    InSuper.RequestedTrickId = 2;
    InSuper.bHoldTrick = 1;
    FRiderStepResult RSuper{};
    for (int i = 0; i < 100; ++i) {
        RSuper = StepRiderBody(Cfg, Super, InSuper, false, kSimDt);
    }
    MM_CHECK(RSuper.EffectiveInertiaLocal.M[1][1] > RNeutral.EffectiveInertiaLocal.M[1][1] * 1.15f);
    MM_CHECK((Super.GripMask & GripBit::AllFeet) == 0);
}

MM_TEST("RiderBody_PreloadChargesOnCrouchAndReleasesPopImpulse") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FSimState S{};
    FSimInput In{};
    In.RiderX = -0.9f; // Pull back/crouch to charge preload on ground
    for (int i = 0; i < 72; ++i) {
        StepRiderBody(Cfg, S, In, true, kSimDt);
    }
    MM_CHECK(S.PreloadCharge > 0.6f);

    // Flick upward -> emits pop boost
    In.RiderX = 0.8f;
    In.bPreloadFlickUp = 1;
    const FRiderStepResult Pop = StepRiderBody(Cfg, S, In, true, kSimDt);
    MM_CHECK(Pop.bPreloadPopTriggered);
    MM_CHECK(Pop.PreloadPopImpulseNs > 250.0f);
    MM_CHECK_NEAR(S.PreloadCharge, 0.0f, 1e-4f);
}
