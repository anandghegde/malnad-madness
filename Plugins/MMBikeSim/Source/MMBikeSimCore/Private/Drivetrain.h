#pragma once

#include "SimConfig.h"

namespace mm::sim {

struct FDrivetrainResult {
    float RearDriveTorqueNm = 0.0f;
    float FrontBrakeTorqueNm = 0.0f;
    float RearBrakeTorqueNm = 0.0f;
    float DeltaRearWheelSpinRadS = 0.0f; // For air gyroscopic pitch reaction
};

float SampleEngineTorqueNm(const FBikePhysicsConfig& Bike, float Rpm, float Throttle);

FDrivetrainResult StepDrivetrain(
    const FSimConfig& Cfg,
    FSimState& InOutState,
    const FSimInput& Input,
    float RearTyreReactionTorqueNm,
    float Dt);

} // namespace mm::sim
