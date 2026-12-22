#pragma once

#include "BikeSimulator.h"
#include <array>
#include <cstdint>
#include <vector>

namespace mm::sim {

// Session Marker: one-button drop pin & instant warp-back (WLD-09)
struct FSessionMarker {
    Vec3 Position{};
    float YawRad = 0.0f;
    bool bValid = false;
};

// Map coordinate bounds for 6-character shareable Line Codes (default 4 km x 4 km = 16 km² open world)
struct FLineCodeBounds {
    float MinX = -2000.0f;
    float MaxX = 2000.0f;
    float MinY = -2000.0f;
    float MaxY = 2000.0f;
};

MMBIKESIMCORE_API FSessionMarker DropSessionMarker(const FSimState& State);
MMBIKESIMCORE_API FSimState WarpToSessionMarker(const FSessionMarker& Marker, const FSimConfig& Cfg, float HeightOffsetM = 0.52f);

// Crockford Base32 6-character Line Code with 4-bit checksum (WLD-09)
MMBIKESIMCORE_API bool EncodeLineCode(const FSessionMarker& Marker, char OutCode[7], const FLineCodeBounds& Bounds = {});
MMBIKESIMCORE_API bool DecodeLineCode(const char* Code, FSessionMarker& OutMarker, const FLineCodeBounds& Bounds = {});

// Compact ghost-run sample & 30 Hz track player (WLD-09, NET-09)
struct FGhostSample {
    float TimeSec = 0.0f;
    Vec3 Position{};
    Quat Orientation = Quat::Identity();
    uint16_t ActiveTrickId = 0;
    uint8_t TrickPhaseQuant = 0; // 0..255
    uint8_t Flags = 0;
};

class MMBIKESIMCORE_API FGhostTrack {
public:
    void Clear();
    void RecordSample(float TimeSec, const FSimState& State, float MinIntervalSec = 1.0f / 30.0f);
    bool SampleAtTime(float TimeSec, FGhostSample& OutSample) const;

    size_t GetSampleCount() const { return Samples.size(); }
    float GetDurationSec() const { return Samples.empty() ? 0.0f : Samples.back().TimeSec; }
    const std::vector<FGhostSample>& GetSamples() const { return Samples; }

private:
    std::vector<FGhostSample> Samples;
};

// Single-player 30 Hz Rewind ring buffer (PHY-14, PHYSICS_SPEC §7.2: 450 snapshots = 15 s, ~144 KB, zero allocations)
template <size_t Capacity = 450>
class FRewindBuffer {
public:
    static constexpr uint32_t kCaptureStrideTicks = 8; // 240 Hz / 8 = 30 Hz

    void Clear() {
        WriteHead = 0;
        StoredCount = 0;
    }

    void Record(const FSimState& State) {
        if (StoredCount > 0) {
            const FSimState& Prev = Snapshots[(WriteHead + Capacity - 1) % Capacity];
            if (State.Tick <= Prev.Tick || (State.Tick - Prev.Tick) < kCaptureStrideTicks) {
                return;
            }
        }
        Snapshots[WriteHead] = State;
        WriteHead = (WriteHead + 1) % Capacity;
        if (StoredCount < Capacity) {
            ++StoredCount;
        }
    }

    size_t Count() const { return StoredCount; }
    bool CanRewind() const { return StoredCount > 1; }
    float StoredDurationSec() const {
        return (StoredCount > 1)
            ? static_cast<float>(StoredCount - 1) * (static_cast<float>(kCaptureStrideTicks) * kSimDt)
            : 0.0f;
    }

    // StepsAgo = 0 returns latest snapshot; StepsAgo = StoredCount-1 returns oldest snapshot.
    bool TryGetStepsAgo(size_t StepsAgo, FSimState& OutState) const {
        if (StoredCount == 0 || StepsAgo >= StoredCount) return false;
        const size_t Idx = (WriteHead + Capacity - 1 - StepsAgo) % Capacity;
        OutState = Snapshots[Idx];
        return true;
    }

    // Rewinds back by SecondsAgo and trims newer snapshots so simulation resumes cleanly from that state.
    bool RewindBySeconds(float SecondsAgo, FSimState& OutState) {
        if (StoredCount == 0) return false;
        const float StepSec = static_cast<float>(kCaptureStrideTicks) * kSimDt;
        const size_t StepsAgo = std::min(
            StoredCount - 1,
            static_cast<size_t>(std::max(0.0f, std::round(SecondsAgo / StepSec))));
        if (!TryGetStepsAgo(StepsAgo, OutState)) return false;

        // Trim newer entries beyond the rewound snapshot
        WriteHead = (WriteHead + Capacity - StepsAgo) % Capacity;
        StoredCount -= StepsAgo;
        return true;
    }

private:
    std::array<FSimState, Capacity> Snapshots{};
    size_t WriteHead = 0;
    size_t StoredCount = 0;
};

// Garage upgrades & tuning loadout baked directly into real FBikePhysicsConfig parameters (PHY-15, PRD §7.3, SPEC §6)
struct FBikeUpgradeLoadout {
    uint8_t EngineStage = 0;              // 0..3 (engine/exhaust/ECU powerband upgrade)
    bool bTitaniumSubframe = false;       // -5 kg dry mass, -10% chassis inertia
    bool bFMXSeatCutouts = false;         // +15% trick recovery speed
    bool bFreestyleShockValving = false;  // +12% pre-load launch efficiency + upper rebound relief
    bool bStuntHandBrakeKit = false;      // +20% front & rear brake torque authority
    uint8_t FrontSprocketTeeth = 13;      // 11..16 (stock ~13)
    uint8_t RearSprocketTeeth = 48;       // 42..56 (stock ~48 -> 3.692 final drive)
    int8_t FrontCompClicks = 10;          // 0..20
    int8_t FrontReboundClicks = 10;       // 0..20
    int8_t RearCompClicks = 10;           // 0..20
    int8_t RearReboundClicks = 10;        // 0..20
};

MMBIKESIMCORE_API FBikePhysicsConfig BakeUpgradedBikeConfig(const FBikePhysicsConfig& Base, const FBikeUpgradeLoadout& Loadout);

} // namespace mm::sim
