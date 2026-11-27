#pragma once

#include "SimConfig.h"

namespace mm::sim {

struct FRiderStepResult {
    Vec3 ReactionForceLocal{};      // Equal-and-opposite force on chassis in local space
    Vec3 ReactionTorqueLocal{};     // Torque on chassis in local space
    Vec3 CombinedComLocal{};
    Mat3 EffectiveInertiaLocal{};
    float RiderSeparationM = 0.0f;
    float PreloadPopImpulseNs = 0.0f;
    bool bPreloadPopTriggered = false;
    bool bMissingLandingGrips = false;
};

FRiderStepResult StepRiderBody(
    const FSimConfig& Cfg,
    FSimState& InOutState,
    const FSimInput& Input,
    bool bAnyWheelGrounded,
    float Dt);

} // namespace mm::sim
