#pragma once

#include "SimMath.h"
#include <cstdint>
#include <type_traits>

namespace mm::sim {

enum class EBikeClass : uint8_t {
    Retro2TScrambler = 0,
    TwoStroke125,
    TwoStroke250,
    FourStroke250F,
    FourStroke450F,
    FreestyleSpec,
    Count
};

enum class ESurfaceType : uint8_t {
    DryLaterite = 0,
    WetLaterite,
    Loam,
    Sand,
    MudDeep,
    Gravel,
    RockDry,
    Grass,
    Tarmac,
    Wood,
    ShallowWater,
    FloodedSpillway,
    MangaloreTile,
    Count
};

enum class ETyreCompound : uint8_t {
    HardPack = 0,
    Intermediate,
    SoftMudPaddle,
    StreetStunt,
    Count
};

enum class EControlPreset : uint8_t {
    Arcade = 0,
    Pro
};

enum class ELandingGrade : uint8_t {
    None = 0,
    Perfect,
    Good,
    SketchySave,
    Bail
};

namespace GripBit {
    inline constexpr uint8_t LeftHand  = 1u << 0;
    inline constexpr uint8_t RightHand = 1u << 1;
    inline constexpr uint8_t LeftFoot  = 1u << 2;
    inline constexpr uint8_t RightFoot = 1u << 3;
    inline constexpr uint8_t Seat      = 1u << 4;
    inline constexpr uint8_t AllHands  = LeftHand | RightHand;
    inline constexpr uint8_t AllFeet   = LeftFoot | RightFoot;
    inline constexpr uint8_t FullGrip  = AllHands | AllFeet | Seat;
}

namespace StateFlag {
    inline constexpr uint8_t Bailed     = 1u << 0;
    inline constexpr uint8_t FullGaali  = 1u << 1;
    inline constexpr uint8_t Scrubbing  = 1u << 2;
    inline constexpr uint8_t WallRiding = 1u << 3;
    inline constexpr uint8_t SimPure    = 1u << 4;
}

struct FSimInput {
    float SteerLean = 0.0f;       // [-1..1] Left stick X (+1 = right lean/turn, -1 = left)
    float RiderX = 0.0f;          // [-1..1] Right stick Y (+1 = forward, -1 = back)
    float RiderY = 0.0f;          // [-1..1] Right stick X (+1 = left, -1 = right)
    float Throttle = 0.0f;        // [0..1] RT
    float FrontBrake = 0.0f;      // [0..1] LT
    float RearBrake = 0.0f;       // [0..1] B (stunt hand-brake)
    float Clutch = 0.0f;          // [0..1] LB (0 = engaged, 1 = pulled/disengaged)
    uint16_t RequestedTrickId = 0;// 0 = none; >0 while holding RB / LB+RB trick
    int8_t ShiftDelta = 0;        // -1 down, +1 up (manual gearbox)
    uint8_t bPreloadButton = 0;   // Arcade X pre-load button
    uint8_t bPreloadFlickUp = 0;  // Pro right-stick upward pop pulse
    uint8_t bHoldTrick = 0;       // 1 while holding trick extension
};

struct alignas(16) FWheelState {
    float Compression = 0.0f;      // m [0..s_max]
    float CompressionVel = 0.0f;   // m/s (+ = compressing)
    float SpinRate = 0.0f;         // rad/s (+ = forward rolling)
    float SlipLongFiltered = 0.0f;
    float SlipLatFiltered = 0.0f;
    float SteerAngle = 0.0f;       // rad (+ = steer left)
    uint8_t LastSurfaceId = 0;
    uint8_t bGrounded = 0;
    uint16_t Pad = 0;
};

struct alignas(16) FSimState {
    uint32_t Tick = 0;
    Vec3 Position{};
    Quat Orientation = Quat::Identity();
    Vec3 LinearVel{};
    Vec3 AngularVel{};             // World-space angular velocity (rad/s)
    Vec3 RiderOffset{};            // Local bike space (m)
    Vec3 RiderVel{};               // Local bike space (m/s)
    FWheelState FrontWheel{};
    FWheelState RearWheel{};
    float EngineRPM = 2000.0f;
    float ClutchSlip = 0.0f;
    float ShiftTimer = 0.0f;
    float AirTime = 0.0f;
    float PreloadCharge = 0.0f;    // [0..1]
    float TrickPhase = 0.0f;       // [0..1]
    float LastNormalLoadN = 0.0f;
    float LandingCooldown = 0.0f;
    uint16_t ActiveTrickId = 0;
    uint8_t CurrentGear = 1;       // 1..NumGears
    uint8_t GripMask = GripBit::FullGrip;
    uint8_t Flags = 0;
    uint8_t Pad[3] = {0, 0, 0};
};

static_assert(std::is_trivially_copyable_v<FWheelState>, "FWheelState must be POD");
static_assert(std::is_trivially_copyable_v<FSimState>, "FSimState must be POD for rollback");
static_assert(sizeof(FSimState) <= 320, "FSimState must stay <= 320 bytes");

struct FSimStepEvents {
    ELandingGrade LandingGrade = ELandingGrade::None;
    bool bBailedThisStep = false;
    bool bPreloadPopped = false;
    bool bScrubDetected = false;
    bool bWallRideActive = false;
    bool bSahyadriLaunched = false;
    float PeakLandingImpulseN = 0.0f;
    float MaxWheelSlip = 0.0f;
    float FrontNormalLoadN = 0.0f;
    float RearNormalLoadN = 0.0f;
};

} // namespace mm::sim
