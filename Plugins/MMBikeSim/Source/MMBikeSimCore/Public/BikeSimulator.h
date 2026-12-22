#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"
#include <array>

namespace mm::sim {

class MMBIKESIMCORE_API BikeSimulator {
public:
    static FSimState MakeInitialState(const Vec3& Pos, const Quat& Orient, const FSimConfig& Cfg);

    static FSimStepEvents Step(
        FSimState& InOutState,
        const FSimInput& RawInput,
        const FSimConfig& Cfg,
        const ITerrainQuery& Terrain,
        float Dt = kSimDt);
};

template <size_t Capacity = 128>
class FRollbackBuffer {
public:
    void Push(const FSimState& State, const FSimInput& Input) {
        const size_t Slot = State.Tick % Capacity;
        States[Slot] = State;
        Inputs[Slot] = Input;
        Valid[Slot] = true;
        LatestTick = State.Tick;
    }

    bool TryGet(uint32_t Tick, FSimState& OutState, FSimInput& OutInput) const {
        const size_t Slot = Tick % Capacity;
        if (!Valid[Slot] || States[Slot].Tick != Tick) return false;
        OutState = States[Slot];
        OutInput = Inputs[Slot];
        return true;
    }

    // Replays buffered inputs from CorrectedState.Tick through LatestTick inclusive
    FSimState Reconcile(const FSimState& CorrectedState, const FSimConfig& Cfg,
                        const ITerrainQuery& Terrain, float Dt = kSimDt) {
        FSimState Cur = CorrectedState;
        for (uint32_t T = CorrectedState.Tick; T <= LatestTick; ++T) {
            const size_t Slot = T % Capacity;
            if (!Valid[Slot] || States[Slot].Tick != T) break;
            BikeSimulator::Step(Cur, Inputs[Slot], Cfg, Terrain, Dt);
            States[(T + 1) % Capacity] = Cur;
        }
        return Cur;
    }

    uint32_t GetLatestTick() const { return LatestTick; }

private:
    std::array<FSimState, Capacity> States{};
    std::array<FSimInput, Capacity> Inputs{};
    std::array<bool, Capacity> Valid{};
    uint32_t LatestTick = 0;
};

} // namespace mm::sim
