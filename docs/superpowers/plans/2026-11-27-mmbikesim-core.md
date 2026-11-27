# MMBikeSimCore Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the standalone, engine-agnostic C++20 `MMBikeSimCore` 240 Hz dirt-bike & rider physics library and its headless CTest verification/benchmark suite satisfying every Phase 0 exit criterion in [docs/PHYSICS_SPEC.md](../../PHYSICS_SPEC.md).

**Architecture:** `MMBikeSimCore` lives under `Plugins/MMBikeSim/Source/MMBikeSimCore` with zero Unreal Engine dependencies, using right-handed SI units (m, kg, s, rad, Z-up, `+X` forward, `+Y` left), fixed 240 Hz stepping, a trivially copyable POD `FSimState` (`≤ 320` bytes) for rollback/rewind, and an abstract `ITerrainQuery` interface backed in tests by analytic terrains (`Flat`, `Slope`, `JumpRamp`, `VerticalCylinder`). Each physical subsystem (math/presets, suspension, tyre + drivetrain, rider body + tricks, full simulator integration) is isolated in its own header/source pair and verified via strict TDD.

**Tech Stack:** C++20 (`clang++` / MSVC), CMake ≥ 3.22, Ninja, CTest, zero external dependencies (self-contained `TestHarness.h`), strict IEEE-754 floating-point (`-fno-fast-math` / `/fp:precise`).

---

## File Structure

```text
Plugins/MMBikeSim/
├── CMakeLists.txt                              # Builds MMBikeSimCore static lib + mmbikesim_tests executable (CTest)
└── Source/
    ├── MMBikeSimCore/
    │   ├── Public/
    │   │   ├── SimMath.h                       # Vec3, Quat, Mat3, Clamp, Lerp, inertia helpers
    │   │   ├── SimTypes.h                      # Enums, FSimInput, FWheelState, FSimState (POD <= 320B), FSimStepEvents
    │   │   ├── SimConfig.h                     # Bike, Tyre, Surface, Trick, Assist configs + FSimConfig + preset factories
    │   │   ├── TerrainQuery.h                  # FGroundHit, ITerrainQuery interface
    │   │   └── BikeSimulator.h                 # BikeSimulator::Step + FRollbackBuffer<128>
    │   └── Private/
    │       ├── SimPresets.cpp                  # 6 bike classes, 13 Malnad surfaces, 4 tyre compounds, core tricks, Arcade/Pro assists
    │       ├── Suspension.h / Suspension.cpp   # 5-ray wheel arc probe, rising-rate spring, hydraulic bump-stop, asymmetric damping
    │       ├── TyreModel.h / TyreModel.cpp     # Slip relaxation, load sensitivity, Pacejka + camber thrust + friction ellipse
    │       ├── Drivetrain.h / Drivetrain.cpp   # 16-pt torque curve, wet clutch, gearbox, shift cut, front/rear brakes
    │       ├── RiderBody.h / RiderBody.cpp     # 3-DOF spring-damper rider mass, pre-load pop, trick CoM/inertia/grip, parallel-axis I_eff
    │       └── BikeSimulator.cpp               # Full 240 Hz 9-stage step, steering/lean, air gyro, aero, landing grading, bail
    └── MMBikeSimTests/
        ├── TestHarness.h                       # Zero-dependency test registry, MM_TEST / MM_CHECK / MM_CHECK_NEAR macros
        ├── TestTerrains.h                      # Analytic Flat, Slope, JumpRamp, VerticalCylinder (Savu Baavi) terrains
        ├── main.cpp                            # Runs registered tests, optional filter arg, returns non-zero on failure
        ├── TestMathAndState.cpp                # Task 1: Math ops, POD size asserts, preset tables
        ├── TestSuspension.cpp                  # Task 2: Static sag, rising-rate stiffness, bump-stop, heavy drop absorption
        ├── TestTyreAndDrivetrain.cpp           # Task 3: Camber thrust, friction ellipse, wet/dry surfaces, 2T vs 4T & clutch
        ├── TestRiderAndPreload.cpp             # Task 4: Rider coupling, trick inertia speedup, grip bail, preload charge/pop
        └── TestFullSimAndGates.cpp             # Task 5 & 6: All 8 Phase 0 spec verification gates + p99 <= 0.15 ms benchmark
```

---

### Task 1: CMake Scaffold, Math (`SimMath.h`), POD State (`SimTypes.h`), Configs & Presets (`SimConfig.h` / `SimPresets.cpp`)

**Files:**
- Create: `Plugins/MMBikeSim/CMakeLists.txt`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/SimMath.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/SimTypes.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/SimConfig.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/SimPresets.cpp`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestHarness.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/main.cpp`
- Test: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestMathAndState.cpp`

- [ ] **Step 1: Create `CMakeLists.txt`, `TestHarness.h`, `main.cpp`, and failing `TestMathAndState.cpp`**

Create `Plugins/MMBikeSim/CMakeLists.txt`:
```cmake
cmake_minimum_required(VERSION 3.22)
project(MMBikeSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(MMBikeSimCore STATIC
    Source/MMBikeSimCore/Private/SimPresets.cpp
)

target_include_directories(MMBikeSimCore
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimCore/Public
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimCore/Private
)

if(MSVC)
    target_compile_options(MMBikeSimCore PRIVATE /W4 /fp:precise)
else()
    target_compile_options(MMBikeSimCore PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
endif()

enable_testing()

add_executable(mmbikesim_tests
    Source/MMBikeSimTests/main.cpp
    Source/MMBikeSimTests/TestMathAndState.cpp
)

target_link_libraries(mmbikesim_tests PRIVATE MMBikeSimCore)
target_include_directories(mmbikesim_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimTests)

if(MSVC)
    target_compile_options(mmbikesim_tests PRIVATE /W4 /fp:precise)
else()
    target_compile_options(mmbikesim_tests PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
endif()

add_test(NAME MMBikeSimAllTests COMMAND mmbikesim_tests)
```

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestHarness.h`:
```cpp
#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace mm::test {

struct TestCase {
    std::string Name;
    std::function<void()> Fn;
};

inline std::vector<TestCase>& Registry() {
    static std::vector<TestCase> Tests;
    return Tests;
}

inline int& FailureCount() {
    static int Failures = 0;
    return Failures;
}

struct Registrar {
    Registrar(const char* Name, std::function<void()> Fn) {
        Registry().push_back({Name, std::move(Fn)});
    }
};

inline void Check(bool Cond, const char* Expr, const char* File, int Line) {
    if (!Cond) {
        std::fprintf(stderr, "  FAIL %s:%d: %s\n", File, Line, Expr);
        ++FailureCount();
    }
}

inline void CheckNear(double A, double B, double Tol, const char* ExprA, const char* ExprB, const char* File, int Line) {
    if (!std::isfinite(A) || !std::isfinite(B) || std::fabs(A - B) > Tol) {
        std::fprintf(stderr, "  FAIL %s:%d: |%s (%.6f) - %s (%.6f)| > %.6f\n",
                     File, Line, ExprA, A, ExprB, B, Tol);
        ++FailureCount();
    }
}

} // namespace mm::test

#define MM_CONCAT_IMPL(a, b) a##b
#define MM_CONCAT(a, b) MM_CONCAT_IMPL(a, b)

#define MM_TEST(Name)                                                          \
    static void MM_CONCAT(mm_test_fn_, __LINE__)();                            \
    static ::mm::test::Registrar MM_CONCAT(mm_test_reg_, __LINE__)(            \
        Name, &MM_CONCAT(mm_test_fn_, __LINE__));                              \
    static void MM_CONCAT(mm_test_fn_, __LINE__)()

#define MM_CHECK(Expr) ::mm::test::Check(static_cast<bool>(Expr), #Expr, __FILE__, __LINE__)
#define MM_CHECK_NEAR(A, B, Tol) ::mm::test::CheckNear((A), (B), (Tol), #A, #B, __FILE__, __LINE__)
```

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/main.cpp`:
```cpp
#include "TestHarness.h"
#include <cstdio>
#include <cstring>

int main(int argc, char** argv) {
    const char* Filter = (argc > 1) ? argv[1] : nullptr;
    int Executed = 0;
    int FailedTests = 0;

    for (const auto& Test : mm::test::Registry()) {
        if (Filter && Test.Name.find(Filter) == std::string::npos) {
            continue;
        }
        const int PrevFailures = mm::test::FailureCount();
        std::printf("[ RUN  ] %s\n", Test.Name.c_str());
        Test.Fn();
        ++Executed;
        if (mm::test::FailureCount() == PrevFailures) {
            std::printf("[ PASS ] %s\n", Test.Name.c_str());
        } else {
            std::printf("[ FAIL ] %s\n", Test.Name.c_str());
            ++FailedTests;
        }
    }

    std::printf("\nSummary: %d executed, %d failed tests (%d assertion failures)\n",
                Executed, FailedTests, mm::test::FailureCount());
    return (FailedTests == 0 && Executed > 0) ? 0 : 1;
}
```

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestMathAndState.cpp`:
```cpp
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
```

- [ ] **Step 2: Run CMake configure/build to verify it fails before core headers exist**

Run:
```bash
cmake -S Plugins/MMBikeSim -B Plugins/MMBikeSim/build -G Ninja && cmake --build Plugins/MMBikeSim/build
```
Expected: FAIL because `SimPresets.cpp`, `SimMath.h`, `SimTypes.h`, and `SimConfig.h` do not exist yet.

- [ ] **Step 3: Implement `SimMath.h`, `SimTypes.h`, `SimConfig.h`, and `SimPresets.cpp`**

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/SimMath.h`:
```cpp
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mm::sim {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 6.28318530717958647692f;
inline constexpr float kDegToRad = kPi / 180.0f;
inline constexpr float kRadToDeg = 180.0f / kPi;
inline constexpr float kGravity = 9.81f;
inline constexpr float kSimDt = 1.0f / 240.0f;

inline float Clamp(float V, float Lo, float Hi) {
    return std::max(Lo, std::min(V, Hi));
}

inline float Lerp(float A, float B, float T) {
    return A + (B - A) * T;
}

struct Vec3 {
    float X = 0.0f;
    float Y = 0.0f;
    float Z = 0.0f;

    Vec3 operator+(const Vec3& O) const { return {X + O.X, Y + O.Y, Z + O.Z}; }
    Vec3 operator-(const Vec3& O) const { return {X - O.X, Y - O.Y, Z - O.Z}; }
    Vec3 operator-() const { return {-X, -Y, -Z}; }
    Vec3 operator*(float S) const { return {X * S, Y * S, Z * S}; }
    Vec3 operator/(float S) const { return {X / S, Y / S, Z / S}; }
    Vec3& operator+=(const Vec3& O) { X += O.X; Y += O.Y; Z += O.Z; return *this; }
    Vec3& operator-=(const Vec3& O) { X -= O.X; Y -= O.Y; Z -= O.Z; return *this; }
    Vec3& operator*=(float S) { X *= S; Y *= S; Z *= S; return *this; }
};

inline Vec3 operator*(float S, const Vec3& V) { return {V.X * S, V.Y * S, V.Z * S}; }

inline float Dot(const Vec3& A, const Vec3& B) {
    return A.X * B.X + A.Y * B.Y + A.Z * B.Z;
}

inline Vec3 Cross(const Vec3& A, const Vec3& B) {
    return {
        A.Y * B.Z - A.Z * B.Y,
        A.Z * B.X - A.X * B.Z,
        A.X * B.Y - A.Y * B.X
    };
}

inline float LengthSq(const Vec3& V) { return Dot(V, V); }
inline float Length(const Vec3& V) { return std::sqrt(LengthSq(V)); }

inline Vec3 Normalize(const Vec3& V, const Vec3& Fallback = {1.0f, 0.0f, 0.0f}) {
    const float L = Length(V);
    return (L > 1e-6f) ? (V / L) : Fallback;
}

inline Vec3 ClampMagnitude(const Vec3& V, float MaxLen) {
    const float L = Length(V);
    return (L > MaxLen && L > 1e-6f) ? (V * (MaxLen / L)) : V;
}

struct Quat {
    float X = 0.0f;
    float Y = 0.0f;
    float Z = 0.0f;
    float W = 1.0f;

    static Quat Identity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    static Quat FromAxisAngle(const Vec3& Axis, float AngleRad) {
        const Vec3 N = Normalize(Axis, {0.0f, 0.0f, 1.0f});
        const float Half = AngleRad * 0.5f;
        const float S = std::sin(Half);
        return {N.X * S, N.Y * S, N.Z * S, std::cos(Half)};
    }

    Quat Normalized() const {
        const float L = std::sqrt(X * X + Y * Y + Z * Z + W * W);
        if (L <= 1e-6f) return Identity();
        const float Inv = 1.0f / L;
        return {X * Inv, Y * Inv, Z * Inv, W * Inv};
    }

    Quat Conjugate() const { return {-X, -Y, -Z, W}; }

    Quat operator*(const Quat& R) const {
        return {
            W * R.X + X * R.W + Y * R.Z - Z * R.Y,
            W * R.Y - X * R.Z + Y * R.W + Z * R.X,
            W * R.Z + X * R.Y - Y * R.X + Z * R.W,
            W * R.W - X * R.X - Y * R.Y - Z * R.Z
        };
    }

    Vec3 Rotate(const Vec3& V) const {
        const Vec3 U{X, Y, Z};
        const Vec3 T = Cross(U, V) * 2.0f;
        return V + T * W + Cross(U, T);
    }

    Vec3 Unrotate(const Vec3& V) const {
        return Conjugate().Rotate(V);
    }

    Vec3 Forward() const { return Rotate({1.0f, 0.0f, 0.0f}); }
    Vec3 Left() const { return Rotate({0.0f, 1.0f, 0.0f}); }
    Vec3 Up() const { return Rotate({0.0f, 0.0f, 1.0f}); }
};

inline float QuatDot(const Quat& A, const Quat& B) {
    return A.X * B.X + A.Y * B.Y + A.Z * B.Z + A.W * B.W;
}

inline Quat IntegrateQuatWorldAngVel(const Quat& Q, const Vec3& OmegaWorld, float Dt) {
    const Quat Spin{OmegaWorld.X, OmegaWorld.Y, OmegaWorld.Z, 0.0f};
    const Quat QDot = Spin * Q;
    Quat Next{
        Q.X + 0.5f * Dt * QDot.X,
        Q.Y + 0.5f * Dt * QDot.Y,
        Q.Z + 0.5f * Dt * QDot.Z,
        Q.W + 0.5f * Dt * QDot.W
    };
    return Next.Normalized();
}

struct Mat3 {
    float M[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    static Mat3 Diagonal(const Vec3& D) {
        Mat3 R{};
        R.M[0][0] = D.X; R.M[0][1] = 0.0f; R.M[0][2] = 0.0f;
        R.M[1][0] = 0.0f; R.M[1][1] = D.Y; R.M[1][2] = 0.0f;
        R.M[2][0] = 0.0f; R.M[2][1] = 0.0f; R.M[2][2] = D.Z;
        return R;
    }

    Vec3 Mul(const Vec3& V) const {
        return {
            M[0][0] * V.X + M[0][1] * V.Y + M[0][2] * V.Z,
            M[1][0] * V.X + M[1][1] * V.Y + M[1][2] * V.Z,
            M[2][0] * V.X + M[2][1] * V.Y + M[2][2] * V.Z
        };
    }

    Mat3 operator+(const Mat3& O) const {
        Mat3 R{};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                R.M[r][c] = M[r][c] + O.M[r][c];
        return R;
    }

    Mat3 Inverse() const {
        const float C00 = M[1][1] * M[2][2] - M[1][2] * M[2][1];
        const float C01 = -(M[1][0] * M[2][2] - M[1][2] * M[2][0]);
        const float C02 = M[1][0] * M[2][1] - M[1][1] * M[2][0];
        const float Det = M[0][0] * C00 + M[0][1] * C01 + M[0][2] * C02;
        if (std::fabs(Det) < 1e-8f) {
            return Diagonal({1.0f, 1.0f, 1.0f});
        }
        const float InvDet = 1.0f / Det;
        Mat3 R{};
        R.M[0][0] = C00 * InvDet;
        R.M[0][1] = -(M[0][1] * M[2][2] - M[0][2] * M[2][1]) * InvDet;
        R.M[0][2] = (M[0][1] * M[1][2] - M[0][2] * M[1][1]) * InvDet;
        R.M[1][0] = C01 * InvDet;
        R.M[1][1] = (M[0][0] * M[2][2] - M[0][2] * M[2][0]) * InvDet;
        R.M[1][2] = -(M[0][0] * M[1][2] - M[0][2] * M[1][0]) * InvDet;
        R.M[2][0] = C02 * InvDet;
        R.M[2][1] = -(M[0][0] * M[2][1] - M[0][1] * M[2][0]) * InvDet;
        R.M[2][2] = (M[0][0] * M[1][1] - M[0][1] * M[1][0]) * InvDet;
        return R;
    }
};

inline Mat3 AddParallelAxisInertia(const Mat3& Base, float Mass, const Vec3& Offset) {
    const float R2 = Dot(Offset, Offset);
    Mat3 Shift{};
    Shift.M[0][0] = Mass * (R2 - Offset.X * Offset.X);
    Shift.M[0][1] = -Mass * (Offset.X * Offset.Y);
    Shift.M[0][2] = -Mass * (Offset.X * Offset.Z);
    Shift.M[1][0] = Shift.M[0][1];
    Shift.M[1][1] = Mass * (R2 - Offset.Y * Offset.Y);
    Shift.M[1][2] = -Mass * (Offset.Y * Offset.Z);
    Shift.M[2][0] = Shift.M[0][2];
    Shift.M[2][1] = Shift.M[1][2];
    Shift.M[2][2] = Mass * (R2 - Offset.Z * Offset.Z);
    return Base + Shift;
}

} // namespace mm::sim
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/SimTypes.h`:
```cpp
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
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/SimConfig.h`:
```cpp
#pragma once

#include "SimTypes.h"
#include <array>

namespace mm::sim {

struct FSurfaceConfig {
    float DryMuLong = 0.9f;
    float DryMuLat = 0.85f;
    float WetMuScale = 0.7f;
    float RollingDrag = 0.03f;
    float SinkageMeters = 0.01f;
    float RutRate = 0.2f;
};

struct FTyreCompoundConfig {
    std::array<float, static_cast<size_t>(ESurfaceType::Count)> MuScale{};
    std::array<float, static_cast<size_t>(ESurfaceType::Count)> DragScale{};
    float PeakSlipLong = 0.16f;
    float PeakSlipLatRad = 0.20f;
    float CamberThrustCoeff = 0.55f;
    float LoadSensitivity = 0.12f;
    float LoadRefN = 1800.0f;
    float RelaxLongM = 0.16f;
    float RelaxLatM = 0.22f;
};

struct FSuspensionEndConfig {
    Vec3 MountLocal{};            // Suspension upper mount in bike local frame
    float RakeRad = 0.0f;         // Fork tilt angle (0 for rear)
    float MaxTravelM = 0.30f;
    float PreloadM = 0.03f;
    float SpringRateNPerM = 16000.0f;
    float RisingRateA1 = 0.35f;
    float RisingRateA2 = 0.45f;
    float BumpStopStiffnessN = 18000.0f;
    float CompDampLowNsPerM = 1400.0f;
    float CompDampHighNsPerM = 2800.0f;
    float CompKneeSpeedMs = 1.6f;
    float ReboundDampNsPerM = 2400.0f;
    float WheelRadiusM = 0.33f;
    float WheelInertiaKgM2 = 0.55f;
    int8_t CompClicks = 10;       // 0..20 (10 = neutral 1.0x)
    int8_t ReboundClicks = 10;    // 0..20
    float FreestyleReboundPopBonus = 0.0f; // 0..0.15
};

struct FBikePhysicsConfig {
    EBikeClass BikeClass = EBikeClass::FourStroke250F;
    float DryMassKg = 105.0f;
    float RiderMassKg = 75.0f;
    Vec3 ChassisInertia{20.0f, 41.0f, 35.0f};
    Vec3 RiderBaseInertia{8.0f, 10.0f, 6.0f};
    Vec3 RiderNeutralLocal{-0.12f, 0.0f, 0.42f};
    float WheelbaseM = 1.48f;

    FSuspensionEndConfig FrontSusp{};
    FSuspensionEndConfig RearSusp{};

    // Drivetrain
    float IdleRPM = 1800.0f;
    float RedlineRPM = 12500.0f;
    float EngineInertiaKgM2 = 0.045f;
    float EngineBrakingScale = 0.85f;
    std::array<float, 16> TorqueCurveNm{};
    uint8_t NumGears = 5;
    std::array<float, 6> GearRatios{2.35f, 1.78f, 1.42f, 1.16f, 0.96f, 0.82f};
    float PrimaryRatio = 3.1f;
    float FinalDriveRatio = 3.7f;
    float ClutchMaxTorqueNm = 220.0f;
    float ClutchStiffness = 3.5f;
    float ShiftCutSec = 0.06f;

    // Brakes & controls
    float FrontBrakeMaxNm = 750.0f;
    float RearBrakeMaxNm = 550.0f;
    float MaxLeanRad = 54.0f * kDegToRad;
    float AirPitchTorqueNm = 260.0f;
    float AirRollTorqueNm = 180.0f;
    float AirYawTorqueNm = 170.0f;
    float AeroDragCoeff = 0.58f;
    float TrickRecoveryScale = 1.0f;
    float PreloadPopBonusScale = 1.0f;
};

struct FTrickPhysicsModifier {
    uint16_t TrickId = 0;
    const char* Name = "None";
    Vec3 RiderOffsetDelta{};
    Vec3 InertiaScale{1.0f, 1.0f, 1.0f};
    uint8_t ActiveGripMask = GripBit::FullGrip;
    uint8_t RequiredLandingGrips = GripBit::AllHands | GripBit::AllFeet;
    float EnterSec = 0.18f;
    float RecoverSec = 0.22f;
};

struct FAssistConfig {
    bool bOneStickRider = false;
    bool bAutoClutch = false;
    bool bAutoShift = false;
    bool bArcadePreloadButton = false;
    float StabilityAssist = 0.15f;     // [0..1]
    float TractionControl = 0.0f;      // [0..1]
    float LandingAssist = 0.0f;        // [0..1]
    float WheelieBandDeg = 4.0f;
};

struct FSimConfig {
    FBikePhysicsConfig Bike{};
    FTyreCompoundConfig Tyre{};
    FAssistConfig Assists{};
    std::array<FSurfaceConfig, static_cast<size_t>(ESurfaceType::Count)> Surfaces{};
    std::array<FTrickPhysicsModifier, 8> Tricks{};
    uint8_t NumTricks = 0;

    const FSurfaceConfig& Surface(ESurfaceType T) const {
        const size_t Idx = static_cast<size_t>(T);
        return Surfaces[Idx < Surfaces.size() ? Idx : 0];
    }

    const FTrickPhysicsModifier* FindTrick(uint16_t Id) const {
        for (uint8_t i = 0; i < NumTricks; ++i) {
            if (Tricks[i].TrickId == Id) return &Tricks[i];
        }
        return nullptr;
    }
};

FBikePhysicsConfig MakeBikePreset(EBikeClass Class);
FTyreCompoundConfig MakeTyreCompoundPreset(ETyreCompound Compound);
FAssistConfig MakeAssistPreset(EControlPreset Preset);
FSimConfig MakeDefaultSimConfig(EBikeClass BikeClass, EControlPreset ControlPreset,
                                ETyreCompound Compound = ETyreCompound::Intermediate);

} // namespace mm::sim
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/SimPresets.cpp`:
```cpp
#include "SimConfig.h"
#include <cmath>

namespace mm::sim {

static std::array<FSurfaceConfig, static_cast<size_t>(ESurfaceType::Count)> MakeMalnadSurfaces() {
    std::array<FSurfaceConfig, static_cast<size_t>(ESurfaceType::Count)> S{};
    auto Set = [&](ESurfaceType T, float MuX, float MuY, float Wet, float Drag, float Sink, float Rut) {
        S[static_cast<size_t>(T)] = {MuX, MuY, Wet, Drag, Sink, Rut};
    };
    Set(ESurfaceType::DryLaterite,     0.92f, 0.88f, 0.62f, 0.030f, 0.01f, 0.25f);
    Set(ESurfaceType::WetLaterite,     0.60f, 0.56f, 0.85f, 0.055f, 0.04f, 0.85f);
    Set(ESurfaceType::Loam,            1.05f, 1.00f, 0.82f, 0.045f, 0.05f, 1.00f);
    Set(ESurfaceType::Sand,            0.78f, 0.72f, 1.05f, 0.085f, 0.07f, 0.95f);
    Set(ESurfaceType::MudDeep,         0.48f, 0.42f, 0.78f, 0.130f, 0.11f, 1.00f);
    Set(ESurfaceType::Gravel,          0.75f, 0.68f, 0.88f, 0.040f, 0.02f, 0.30f);
    Set(ESurfaceType::RockDry,         1.02f, 0.98f, 0.45f, 0.018f, 0.00f, 0.00f);
    Set(ESurfaceType::Grass,           0.80f, 0.76f, 0.65f, 0.035f, 0.01f, 0.20f);
    Set(ESurfaceType::Tarmac,          1.18f, 1.15f, 0.78f, 0.014f, 0.00f, 0.00f);
    Set(ESurfaceType::Wood,            0.88f, 0.85f, 0.58f, 0.020f, 0.00f, 0.00f);
    Set(ESurfaceType::ShallowWater,    0.62f, 0.58f, 1.00f, 0.095f, 0.03f, 0.00f);
    Set(ESurfaceType::FloodedSpillway, 0.52f, 0.46f, 1.00f, 0.015f, 0.00f, 0.00f);
    Set(ESurfaceType::MangaloreTile,   0.82f, 0.75f, 0.60f, 0.024f, 0.00f, 0.00f);
    return S;
}

static std::array<float, 16> MakeTorqueCurve(float PeakNm, bool bTwoStroke) {
    // Normalized curve shape from Idle to Redline (16 evenly spaced RPM bins)
    static constexpr std::array<float, 16> Shape2T = {
        0.28f, 0.30f, 0.34f, 0.40f, 0.48f, 0.58f, 0.72f, 0.88f,
        0.98f, 1.00f, 0.97f, 0.90f, 0.78f, 0.62f, 0.44f, 0.20f
    };
    static constexpr std::array<float, 16> Shape4T = {
        0.58f, 0.68f, 0.76f, 0.84f, 0.90f, 0.95f, 0.98f, 1.00f,
        0.99f, 0.96f, 0.91f, 0.85f, 0.78f, 0.70f, 0.58f, 0.35f
    };
    std::array<float, 16> Out{};
    const auto& S = bTwoStroke ? Shape2T : Shape4T;
    for (size_t i = 0; i < 16; ++i) Out[i] = PeakNm * S[i];
    return Out;
}

FBikePhysicsConfig MakeBikePreset(EBikeClass Class) {
    FBikePhysicsConfig B{};
    B.BikeClass = Class;
    B.FrontSusp.MountLocal = {0.74f, 0.0f, 0.05f};
    B.FrontSusp.RakeRad = 27.0f * kDegToRad;
    B.FrontSusp.WheelRadiusM = 0.34f;
    B.FrontSusp.SpringRateNPerM = 14500.0f;
    B.FrontSusp.CompDampLowNsPerM = 1350.0f;
    B.FrontSusp.CompDampHighNsPerM = 2800.0f;
    B.FrontSusp.ReboundDampNsPerM = 2200.0f;

    B.RearSusp.MountLocal = {-0.74f, 0.0f, 0.05f};
    B.RearSusp.RakeRad = 0.0f;
    B.RearSusp.WheelRadiusM = 0.33f;
    B.RearSusp.SpringRateNPerM = 17500.0f;
    B.RearSusp.CompDampLowNsPerM = 1600.0f;
    B.RearSusp.CompDampHighNsPerM = 3300.0f;
    B.RearSusp.ReboundDampNsPerM = 2700.0f;

    switch (Class) {
        case EBikeClass::Retro2TScrambler:
            B.DryMassKg = 122.0f;
            B.ChassisInertia = {23.0f, 46.0f, 40.0f};
            B.WheelbaseM = 1.38f;
            B.FrontSusp.MountLocal.X = 0.69f;
            B.RearSusp.MountLocal.X = -0.69f;
            B.FrontSusp.MaxTravelM = 0.20f;
            B.RearSusp.MaxTravelM = 0.19f;
            B.RedlineRPM = 9500.0f;
            B.EngineBrakingScale = 0.25f;
            B.EngineInertiaKgM2 = 0.038f;
            B.TorqueCurveNm = MakeTorqueCurve(22.0f, true);
            B.TrickRecoveryScale = 0.90f;
            break;
        case EBikeClass::TwoStroke125:
            B.DryMassKg = 94.0f;
            B.ChassisInertia = {17.0f, 35.0f, 30.0f};
            B.WheelbaseM = 1.46f;
            B.FrontSusp.MountLocal.X = 0.73f;
            B.RearSusp.MountLocal.X = -0.73f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 12800.0f;
            B.EngineBrakingScale = 0.20f;
            B.EngineInertiaKgM2 = 0.032f;
            B.TorqueCurveNm = MakeTorqueCurve(26.0f, true);
            B.NumGears = 6;
            B.TrickRecoveryScale = 1.12f;
            break;
        case EBikeClass::TwoStroke250:
            B.DryMassKg = 103.0f;
            B.ChassisInertia = {19.0f, 39.0f, 33.0f};
            B.WheelbaseM = 1.48f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 10500.0f;
            B.EngineBrakingScale = 0.25f;
            B.EngineInertiaKgM2 = 0.038f;
            B.TorqueCurveNm = MakeTorqueCurve(44.0f, true);
            B.TrickRecoveryScale = 1.05f;
            break;
        case EBikeClass::FourStroke250F:
            B.DryMassKg = 105.0f;
            B.ChassisInertia = {20.0f, 41.0f, 35.0f};
            B.WheelbaseM = 1.48f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 13800.0f;
            B.EngineBrakingScale = 0.85f;
            B.EngineInertiaKgM2 = 0.048f;
            B.TorqueCurveNm = MakeTorqueCurve(30.0f, false);
            B.TrickRecoveryScale = 1.00f;
            break;
        case EBikeClass::FourStroke450F:
            B.DryMassKg = 112.0f;
            B.ChassisInertia = {22.0f, 45.0f, 38.0f};
            B.WheelbaseM = 1.49f;
            B.FrontSusp.MountLocal.X = 0.745f;
            B.RearSusp.MountLocal.X = -0.745f;
            B.FrontSusp.MaxTravelM = 0.30f;
            B.RearSusp.MaxTravelM = 0.31f;
            B.RedlineRPM = 11500.0f;
            B.EngineBrakingScale = 1.00f;
            B.EngineInertiaKgM2 = 0.056f;
            B.TorqueCurveNm = MakeTorqueCurve(51.0f, false);
            B.TrickRecoveryScale = 0.94f;
            break;
        case EBikeClass::FreestyleSpec:
        default:
            B.DryMassKg = 98.0f;
            B.ChassisInertia = {17.0f, 34.0f, 29.0f};
            B.WheelbaseM = 1.46f;
            B.FrontSusp.MountLocal.X = 0.73f;
            B.RearSusp.MountLocal.X = -0.73f;
            B.FrontSusp.MaxTravelM = 0.31f;
            B.RearSusp.MaxTravelM = 0.32f;
            B.RearSusp.FreestyleReboundPopBonus = 0.12f;
            B.RedlineRPM = 10800.0f;
            B.EngineBrakingScale = 0.30f;
            B.EngineInertiaKgM2 = 0.036f;
            B.TorqueCurveNm = MakeTorqueCurve(45.0f, true);
            B.TrickRecoveryScale = 1.25f;
            B.PreloadPopBonusScale = 1.15f;
            break;
    }
    return B;
}

FTyreCompoundConfig MakeTyreCompoundPreset(ETyreCompound Compound) {
    FTyreCompoundConfig T{};
    T.MuScale.fill(1.0f);
    T.DragScale.fill(1.0f);
    switch (Compound) {
        case ETyreCompound::HardPack:
            T.MuScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 1.08f;
            T.MuScale[static_cast<size_t>(ESurfaceType::DryLaterite)] = 1.06f;
            T.MuScale[static_cast<size_t>(ESurfaceType::MudDeep)] = 0.78f;
            break;
        case ETyreCompound::SoftMudPaddle:
            T.MuScale[static_cast<size_t>(ESurfaceType::MudDeep)] = 1.32f;
            T.MuScale[static_cast<size_t>(ESurfaceType::WetLaterite)] = 1.20f;
            T.MuScale[static_cast<size_t>(ESurfaceType::Sand)] = 1.18f;
            T.MuScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 0.82f;
            T.DragScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 1.25f;
            break;
        case ETyreCompound::StreetStunt:
            T.MuScale[static_cast<size_t>(ESurfaceType::Tarmac)] = 1.16f;
            T.MuScale[static_cast<size_t>(ESurfaceType::Wood)] = 1.12f;
            T.MuScale[static_cast<size_t>(ESurfaceType::MangaloreTile)] = 1.10f;
            T.MuScale[static_cast<size_t>(ESurfaceType::MudDeep)] = 0.65f;
            break;
        case ETyreCompound::Intermediate:
        default:
            break;
    }
    return T;
}

FAssistConfig MakeAssistPreset(EControlPreset Preset) {
    FAssistConfig A{};
    if (Preset == EControlPreset::Arcade) {
        A.bOneStickRider = true;
        A.bAutoClutch = true;
        A.bAutoShift = true;
        A.bArcadePreloadButton = true;
        A.StabilityAssist = 0.80f;
        A.TractionControl = 0.70f;
        A.LandingAssist = 0.60f;
        A.WheelieBandDeg = 10.0f;
    } else {
        A.bOneStickRider = false;
        A.bAutoClutch = false;
        A.bAutoShift = false;
        A.bArcadePreloadButton = false;
        A.StabilityAssist = 0.10f;
        A.TractionControl = 0.0f;
        A.LandingAssist = 0.0f;
        A.WheelieBandDeg = 4.0f;
    }
    return A;
}

FSimConfig MakeDefaultSimConfig(EBikeClass BikeClass, EControlPreset ControlPreset, ETyreCompound Compound) {
    FSimConfig Cfg{};
    Cfg.Bike = MakeBikePreset(BikeClass);
    Cfg.Tyre = MakeTyreCompoundPreset(Compound);
    Cfg.Assists = MakeAssistPreset(ControlPreset);
    Cfg.Surfaces = MakeMalnadSurfaces();
    Cfg.NumTricks = 5;
    Cfg.Tricks[0] = {1, "BackflipTuck", {0.0f, 0.0f, -0.18f}, {0.82f, 0.72f, 0.85f}, GripBit::FullGrip, GripBit::AllHands | GripBit::AllFeet, 0.14f, 0.16f};
    Cfg.Tricks[1] = {2, "Superman",     {-0.35f, 0.0f, 0.28f}, {1.15f, 1.28f, 1.20f}, GripBit::AllHands, GripBit::AllHands | GripBit::AllFeet, 0.20f, 0.24f};
    Cfg.Tricks[2] = {3, "Namaskara",    {0.02f, 0.0f, 0.14f},  {1.05f, 1.05f, 1.05f}, GripBit::AllFeet | GripBit::Seat, GripBit::AllHands | GripBit::AllFeet, 0.18f, 0.22f};
    Cfg.Tricks[3] = {4, "Cordova",      {0.18f, 0.0f, 0.24f},  {1.12f, 1.18f, 1.10f}, GripBit::AllHands, GripBit::AllHands | GripBit::AllFeet, 0.22f, 0.25f};
    Cfg.Tricks[4] = {5, "HuliPounce",   {-0.05f, 0.0f, 0.10f}, {0.92f, 0.90f, 0.95f}, GripBit::AllHands | GripBit::AllFeet, GripBit::AllHands | GripBit::AllFeet, 0.16f, 0.18f};
    return Cfg;
}

} // namespace mm::sim
```

- [ ] **Step 4: Build and run tests to verify Task 1 passes**

Run:
```bash
cmake -S Plugins/MMBikeSim -B Plugins/MMBikeSim/build -G Ninja && cmake --build Plugins/MMBikeSim/build && ctest --test-dir Plugins/MMBikeSim/build --output-on-failure
```
Expected: `3 executed, 0 failed tests (0 assertion failures)` and CTest reports `100% tests passed`.

- [ ] **Step 5: Commit Task 1**

```bash
git add Plugins/MMBikeSim/CMakeLists.txt Plugins/MMBikeSim/Source/MMBikeSimCore Plugins/MMBikeSim/Source/MMBikeSimTests
git commit -m "feat(sim): scaffold MMBikeSimCore CMake, math, POD state, and presets"
```

---

### Task 2: Terrain Query Interface (`TerrainQuery.h`), Analytic Terrains (`TestTerrains.h`) & Suspension (`Suspension.h/.cpp`)

**Files:**
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/TerrainQuery.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Suspension.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Suspension.cpp`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestTerrains.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestSuspension.cpp`
- Modify: `Plugins/MMBikeSim/CMakeLists.txt`

- [ ] **Step 1: Add `TerrainQuery.h`, `TestTerrains.h`, wire `TestSuspension.cpp` in `CMakeLists.txt`, and write failing suspension tests**

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/TerrainQuery.h`:
```cpp
#pragma once

#include "SimTypes.h"

namespace mm::sim {

struct FGroundHit {
    Vec3 Position{};
    Vec3 Normal{0.0f, 0.0f, 1.0f};
    Vec3 SurfaceVelocity{};
    ESurfaceType Surface = ESurfaceType::DryLaterite;
    float Wetness = 0.0f;
    float RutDepth = 0.0f;
    float RutSlopeLateral = 0.0f;
    float Distance = 0.0f;
    bool bHit = false;
};

class ITerrainQuery {
public:
    virtual ~ITerrainQuery() = default;
    virtual FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float TyreRadius) const = 0;
    virtual bool IsInSahyadriLaunchZone(const Vec3& WorldPos, Vec3& OutLaunchImpulseVel) const {
        (void)WorldPos;
        (void)OutLaunchImpulseVel;
        return false;
    }
};

} // namespace mm::sim
```

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestTerrains.h`:
```cpp
#pragma once

#include "TerrainQuery.h"
#include <cmath>

namespace mm::test {

using namespace mm::sim;

class FlatTerrain final : public ITerrainQuery {
public:
    float HeightZ = 0.0f;
    ESurfaceType Surface = ESurfaceType::DryLaterite;
    float Wetness = 0.0f;

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 Dir = End - Start;
        if (std::fabs(Dir.Z) < 1e-6f) return Hit;
        const float T = (HeightZ - Start.Z) / Dir.Z;
        if (T >= 0.0f && T <= 1.0f) {
            Hit.bHit = true;
            Hit.Position = Start + Dir * T;
            Hit.Normal = {0.0f, 0.0f, 1.0f};
            Hit.Surface = Surface;
            Hit.Wetness = Wetness;
            Hit.Distance = T * Length(Dir);
        }
        return Hit;
    }
};

class SlopedTerrain final : public ITerrainQuery {
public:
    float PitchDownRad = 0.0f; // Positive = slopes downward as +X increases
    ESurfaceType Surface = ESurfaceType::DryLaterite;

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 Normal{std::sin(PitchDownRad), 0.0f, std::cos(PitchDownRad)};
        const Vec3 Dir = End - Start;
        const float Denom = Dot(Dir, Normal);
        if (std::fabs(Denom) < 1e-6f) return Hit;
        const float T = -Dot(Start, Normal) / Denom;
        if (T >= 0.0f && T <= 1.0f) {
            Hit.bHit = true;
            Hit.Position = Start + Dir * T;
            Hit.Normal = Normal;
            Hit.Surface = Surface;
            Hit.Distance = T * Length(Dir);
        }
        return Hit;
    }
};

// Flat run-up until X = RampStartX, smooth upward ramp to RampEndX, flat landing beyond
class JumpRampTerrain final : public ITerrainQuery {
public:
    float RampStartX = 25.0f;
    float RampEndX = 35.0f;
    float RampHeightZ = 3.0f;
    ESurfaceType Surface = ESurfaceType::DryLaterite;

    float HeightAt(float X, Vec3& OutNormal) const {
        if (X <= RampStartX || X > RampEndX) {
            OutNormal = {0.0f, 0.0f, 1.0f};
            return 0.0f;
        }
        const float U = (X - RampStartX) / (RampEndX - RampStartX);
        // Smooth quadratic kicker: z = H * u^2, dz/dx = 2*H*u / L
        const float Z = RampHeightZ * U * U;
        const float Slope = (2.0f * RampHeightZ * U) / (RampEndX - RampStartX);
        OutNormal = Normalize({-Slope, 0.0f, 1.0f});
        return Z;
    }

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 Dir = End - Start;
        const float Len = Length(Dir);
        if (Len < 1e-6f) return Hit;
        // Sample along ray to locate first crossing with z(x)
        constexpr int Steps = 16;
        float PrevDiff = 1e9f;
        for (int i = 0; i <= Steps; ++i) {
            const float T = static_cast<float>(i) / static_cast<float>(Steps);
            const Vec3 P = Start + Dir * T;
            Vec3 N{};
            const float H = HeightAt(P.X, N);
            const float Diff = P.Z - H;
            if (Diff <= 0.0f && i > 0 && PrevDiff >= 0.0f) {
                const float Alpha = PrevDiff / (PrevDiff - Diff + 1e-6f);
                const float TExact = (static_cast<float>(i - 1) + Alpha) / static_cast<float>(Steps);
                const Vec3 PHit = Start + Dir * TExact;
                HeightAt(PHit.X, Hit.Normal);
                Hit.bHit = true;
                Hit.Position = PHit;
                Hit.Surface = Surface;
                Hit.Distance = TExact * Len;
                return Hit;
            }
            if (Diff <= 0.0f && i == 0) {
                Hit.bHit = true;
                Hit.Position = {P.X, P.Y, H};
                Hit.Normal = N;
                Hit.Surface = Surface;
                Hit.Distance = 0.0f;
                return Hit;
            }
            PrevDiff = Diff;
        }
        return Hit;
    }
};

// Savu Baavi vertical wooden cylinder: centered at (0,0,z), inward normal, floor at z=0
class VerticalCylinderTerrain final : public ITerrainQuery {
public:
    float RadiusM = 6.0f;
    float HeightM = 12.0f;
    ESurfaceType Surface = ESurfaceType::Wood;

    FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float /*TyreRadius*/) const override {
        FGroundHit Hit{};
        const Vec3 D = End - Start;
        const float RayLen = Length(D);
        if (RayLen < 1e-6f) return Hit;
        const float A = D.X * D.X + D.Y * D.Y;
        const float B = 2.0f * (Start.X * D.X + Start.Y * D.Y);
        const float C = Start.X * Start.X + Start.Y * Start.Y - RadiusM * RadiusM;
        float BestT = 2.0f;
        Vec3 BestPos{};
        Vec3 BestNormal{0.0f, 0.0f, 1.0f};

        if (A > 1e-8f) {
            const float Disc = B * B - 4.0f * A * C;
            if (Disc >= 0.0f) {
                const float SqrtD = std::sqrt(Disc);
                for (float T : {(-B - SqrtD) / (2.0f * A), (-B + SqrtD) / (2.0f * A)}) {
                    if (T >= 0.0f && T <= 1.0f && T < BestT) {
                        const Vec3 P = Start + D * T;
                        if (P.Z >= 0.0f && P.Z <= HeightM) {
                            BestT = T;
                            BestPos = P;
                            BestNormal = Normalize({-P.X, -P.Y, 0.0f});
                        }
                    }
                }
            }
        }
        if (BestT <= 1.0f) {
            Hit.bHit = true;
            Hit.Position = BestPos;
            Hit.Normal = BestNormal;
            Hit.Surface = Surface;
            Hit.Distance = BestT * RayLen;
        }
        return Hit;
    }
};

} // namespace mm::test
```

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestSuspension.cpp`:
```cpp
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
```

Update `Plugins/MMBikeSim/CMakeLists.txt` to include `Suspension.cpp` in `MMBikeSimCore` and `TestSuspension.cpp` in `mmbikesim_tests`, and add `Source/MMBikeSimCore/Private` to `mmbikesim_tests` include dirs so unit tests can test internal modules directly:
```cmake
add_library(MMBikeSimCore STATIC
    Source/MMBikeSimCore/Private/SimPresets.cpp
    Source/MMBikeSimCore/Private/Suspension.cpp
)
...
add_executable(mmbikesim_tests
    Source/MMBikeSimTests/main.cpp
    Source/MMBikeSimTests/TestMathAndState.cpp
    Source/MMBikeSimTests/TestSuspension.cpp
)

target_link_libraries(mmbikesim_tests PRIVATE MMBikeSimCore)
target_include_directories(mmbikesim_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimTests
    ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimCore/Private
)
```

- [ ] **Step 2: Run build to verify `TestSuspension.cpp` fails**

Run:
```bash
cmake --build Plugins/MMBikeSim/build
```
Expected: FAIL with missing `Suspension.h` / `Suspension.cpp`.

- [ ] **Step 3: Implement `Suspension.h` and `Suspension.cpp`**

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Suspension.h`:
```cpp
#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"

namespace mm::sim {

struct FSuspensionQueryResult {
    FGroundHit Hit{};
    Vec3 ContactPointWorld{};
    Vec3 HubPosWorld{};
    float NormalForceN = 0.0f;
    float CompressionM = 0.0f;
    float CompressionVelMs = 0.0f;
    bool bGrounded = false;
    bool bBottomedOut = false;
};

float ComputeSuspensionForce(const FSuspensionEndConfig& Cfg, float CompressionM, float CompressionVelMs);

FSuspensionQueryResult SolveSuspensionEnd(
    const FSuspensionEndConfig& Cfg,
    const Vec3& ChassisPos,
    const Quat& ChassisOrient,
    const Vec3& ChassisLinVel,
    const Vec3& ChassisAngVel,
    FWheelState& InOutWheel,
    const ITerrainQuery& Terrain,
    float Dt);

} // namespace mm::sim
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Suspension.cpp`:
```cpp
#include "Suspension.h"
#include <cmath>

namespace mm::sim {

static float ClickScale(int8_t Clicks) {
    const float C = Clamp(static_cast<float>(Clicks), 0.0f, 20.0f);
    return Lerp(0.70f, 1.35f, C / 20.0f);
}

float ComputeSuspensionForce(const FSuspensionEndConfig& Cfg, float CompressionM, float CompressionVelMs) {
    const float S = Clamp(CompressionM, 0.0f, Cfg.MaxTravelM);
    const float U = (Cfg.MaxTravelM > 1e-4f) ? (S / Cfg.MaxTravelM) : 0.0f;

    const float Rising = 1.0f + Cfg.RisingRateA1 * U + Cfg.RisingRateA2 * U * U;
    float FSpring = Cfg.SpringRateNPerM * (S + Cfg.PreloadM) * Rising;

    if (U > 0.85f) {
        const float B = (U - 0.85f) / 0.15f;
        FSpring += Cfg.BumpStopStiffnessN * (B * B * B);
    }

    const float CompScale = ClickScale(Cfg.CompClicks);
    const float RebScale = ClickScale(Cfg.ReboundClicks);

    float FDamp = 0.0f;
    if (CompressionVelMs >= 0.0f) {
        if (CompressionVelMs <= Cfg.CompKneeSpeedMs) {
            FDamp = Cfg.CompDampLowNsPerM * CompScale * CompressionVelMs;
        } else {
            FDamp = (Cfg.CompDampLowNsPerM * Cfg.CompKneeSpeedMs +
                     Cfg.CompDampHighNsPerM * (CompressionVelMs - Cfg.CompKneeSpeedMs)) * CompScale;
        }
        if (U > 0.85f) {
            FDamp *= 1.6f; // Extra hydraulic bump-stop compression damping
        }
    } else {
        float UpperRelief = 1.0f;
        if (U < 0.50f && Cfg.FreestyleReboundPopBonus > 0.0f) {
            UpperRelief = 1.0f - Cfg.FreestyleReboundPopBonus;
        }
        FDamp = Cfg.ReboundDampNsPerM * RebScale * UpperRelief * CompressionVelMs;
    }

    return std::max(0.0f, FSpring + FDamp);
}

FSuspensionQueryResult SolveSuspensionEnd(
    const FSuspensionEndConfig& Cfg,
    const Vec3& ChassisPos,
    const Quat& ChassisOrient,
    const Vec3& ChassisLinVel,
    const Vec3& ChassisAngVel,
    FWheelState& InOutWheel,
    const ITerrainQuery& Terrain,
    float Dt) {
    FSuspensionQueryResult Out{};

    // Suspension extension axis in local frame (points downward-forward along fork rake)
    const Vec3 LocalAxis{std::sin(Cfg.RakeRad), 0.0f, -std::cos(Cfg.RakeRad)};
    const Vec3 WorldAxis = ChassisOrient.Rotate(LocalAxis);
    const Vec3 WorldFwd = ChassisOrient.Forward();
    const Vec3 WorldLeft = ChassisOrient.Left();

    const Vec3 MountWorld = ChassisPos + ChassisOrient.Rotate(Cfg.MountLocal);
    const float FullRayLen = Cfg.MaxTravelM + Cfg.WheelRadiusM;

    // 5-ray arc probe across wheel contact patch (center, fore, aft, left-shoulder, right-shoulder)
    const Vec3 Offsets[5] = {
        {0.0f, 0.0f, 0.0f},
        WorldFwd * (Cfg.WheelRadiusM * 0.35f),
        WorldFwd * (-Cfg.WheelRadiusM * 0.35f),
        WorldLeft * 0.045f,
        WorldLeft * -0.045f
    };

    float BestDist = 1e9f;
    FGroundHit BestHit{};
    for (int i = 0; i < 5; ++i) {
        const Vec3 Start = MountWorld + Offsets[i];
        const Vec3 End = Start + WorldAxis * FullRayLen;
        const FGroundHit H = Terrain.ProbeWheelRay(Start, End, Cfg.WheelRadiusM);
        if (H.bHit && H.Distance < BestDist) {
            BestDist = H.Distance;
            BestHit = H;
        }
    }

    const float PrevComp = InOutWheel.Compression;
    if (!BestHit.bHit) {
        // Droop wheel smoothly toward 0 compression when airborne
        const float Droop = std::max(0.0f, PrevComp - 3.0f * Dt);
        InOutWheel.CompressionVel = (Droop - PrevComp) / Dt;
        InOutWheel.Compression = Droop;
        InOutWheel.bGrounded = 0;
        Out.HubPosWorld = MountWorld + WorldAxis * (Cfg.MaxTravelM - Droop);
        return Out;
    }

    const float EffectiveDist = std::max(0.0f, BestDist - BestHit.RutDepth);
    const float NewComp = Clamp(FullRayLen - EffectiveDist, 0.0f, Cfg.MaxTravelM);
    const float CompVel = (NewComp - PrevComp) / Dt;
    const float RawForce = ComputeSuspensionForce(Cfg, NewComp, CompVel);

    // Project along contact normal so force responds cleanly on ramps, berms, and vertical walls
    const float CosAlign = std::max(0.25f, Dot(-WorldAxis, BestHit.Normal));
    Out.NormalForceN = RawForce * CosAlign;
    Out.Hit = BestHit;
    Out.ContactPointWorld = BestHit.Position;
    Out.HubPosWorld = MountWorld + WorldAxis * (Cfg.MaxTravelM - NewComp);
    Out.CompressionM = NewComp;
    Out.CompressionVelMs = CompVel;
    Out.bGrounded = true;
    Out.bBottomedOut = (NewComp >= Cfg.MaxTravelM * 0.96f);

    InOutWheel.Compression = NewComp;
    InOutWheel.CompressionVel = CompVel;
    InOutWheel.LastSurfaceId = static_cast<uint8_t>(BestHit.Surface);
    InOutWheel.bGrounded = 1;
    (void)ChassisLinVel;
    (void)ChassisAngVel;
    return Out;
}

} // namespace mm::sim
```

- [ ] **Step 4: Build and run tests to verify Task 2 passes**

Run:
```bash
cmake --build Plugins/MMBikeSim/build && ctest --test-dir Plugins/MMBikeSim/build --output-on-failure
```
Expected: `6 executed, 0 failed tests (0 assertion failures)`.

- [ ] **Step 5: Commit Task 2**

```bash
git add Plugins/MMBikeSim/CMakeLists.txt Plugins/MMBikeSim/Source/MMBikeSimCore Plugins/MMBikeSim/Source/MMBikeSimTests
git commit -m "feat(sim): add ITerrainQuery, analytic terrains, and progressive suspension solver"
```

---

### Task 3: Tyre Model (`TyreModel.h/.cpp`) & Drivetrain (`Drivetrain.h/.cpp`)

**Files:**
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/TyreModel.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/TyreModel.cpp`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Drivetrain.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Drivetrain.cpp`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestTyreAndDrivetrain.cpp`
- Modify: `Plugins/MMBikeSim/CMakeLists.txt`

- [ ] **Step 1: Add `TyreModel.cpp` / `Drivetrain.cpp` / `TestTyreAndDrivetrain.cpp` to `CMakeLists.txt` and write failing tests**

Update `Plugins/MMBikeSim/CMakeLists.txt` library and test target sources:
```cmake
add_library(MMBikeSimCore STATIC
    Source/MMBikeSimCore/Private/SimPresets.cpp
    Source/MMBikeSimCore/Private/Suspension.cpp
    Source/MMBikeSimCore/Private/TyreModel.cpp
    Source/MMBikeSimCore/Private/Drivetrain.cpp
)
...
add_executable(mmbikesim_tests
    Source/MMBikeSimTests/main.cpp
    Source/MMBikeSimTests/TestMathAndState.cpp
    Source/MMBikeSimTests/TestSuspension.cpp
    Source/MMBikeSimTests/TestTyreAndDrivetrain.cpp
)
```

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestTyreAndDrivetrain.cpp`:
```cpp
#include "TestHarness.h"
#include "SimConfig.h"
#include "TyreModel.h"
#include "Drivetrain.h"

using namespace mm::sim;

MM_TEST("Tyre_CamberThrustAndFrictionEllipse") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FWheelState Wheel{};
    Wheel.SpinRate = 10.0f / 0.33f; // Matching 10 m/s forward speed -> zero slip
    FGroundHit Hit{};
    Hit.bHit = true;
    Hit.Normal = {0.0f, 0.0f, 1.0f};
    Hit.Surface = ESurfaceType::DryLaterite;

    // Bike leaned 30 deg LEFT: Up tilts toward +Y (left)
    const Vec3 BikeUp = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, -30.0f * kDegToRad).Up();
    const FTyreForceResult CamberRes = SolveTyreForces(
        Cfg, Hit, {1.0f, 0.0f, 0.0f}, BikeUp, {10.0f, 0.0f, 0.0f}, 0.33f, 900.0f, Wheel, kSimDt);
    // Camber thrust must push LEFT (+Y) even at zero slip angle
    MM_CHECK(CamberRes.ForceWorld.Y > 150.0f);

    // Heavy spin + heavy lateral slip must stay bounded by combined friction ellipse
    Wheel.SpinRate = 80.0f;
    Wheel.SlipLongFiltered = 0.5f;
    Wheel.SlipLatFiltered = 0.5f;
    const FTyreForceResult Combined = SolveTyreForces(
        Cfg, Hit, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {10.0f, -6.0f, 0.0f}, 0.33f, 900.0f, Wheel, kSimDt);
    const float MaxF = 900.0f * Cfg.Surface(ESurfaceType::DryLaterite).DryMuLong * 1.15f;
    MM_CHECK(Length({Combined.ForceWorld.X, Combined.ForceWorld.Y, 0.0f}) <= MaxF);
}

MM_TEST("Tyre_WetnessReducesGripAndMudPaddleBeatsHardPackInMud") {
    const FSimConfig DryCfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro, ETyreCompound::HardPack);
    const FSimConfig MudCfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro, ETyreCompound::SoftMudPaddle);

    FGroundHit DryLat{}; DryLat.bHit = true; DryLat.Surface = ESurfaceType::DryLaterite; DryLat.Wetness = 0.0f;
    FGroundHit WetLat = DryLat; WetLat.Wetness = 1.0f;
    FGroundHit Mud{}; Mud.bHit = true; Mud.Surface = ESurfaceType::MudDeep; Mud.Wetness = 0.8f;

    FWheelState W1{}; W1.SpinRate = 45.0f; W1.SlipLongFiltered = 0.16f;
    FWheelState W2 = W1;
    const auto RDry = SolveTyreForces(DryCfg, DryLat, {1, 0, 0}, {0, 0, 1}, {10, 0, 0}, 0.33f, 900.0f, W1, kSimDt);
    const auto RWet = SolveTyreForces(DryCfg, WetLat, {1, 0, 0}, {0, 0, 1}, {10, 0, 0}, 0.33f, 900.0f, W2, kSimDt);
    MM_CHECK(RDry.ForceWorld.X > RWet.ForceWorld.X * 1.3f);

    FWheelState W3 = W1, W4 = W1;
    const auto RMudHard = SolveTyreForces(DryCfg, Mud, {1, 0, 0}, {0, 0, 1}, {8, 0, 0}, 0.33f, 900.0f, W3, kSimDt);
    const auto RMudSoft = SolveTyreForces(MudCfg, Mud, {1, 0, 0}, {0, 0, 1}, {8, 0, 0}, 0.33f, 900.0f, W4, kSimDt);
    MM_CHECK(RMudSoft.ForceWorld.X > RMudHard.ForceWorld.X * 1.3f);
}

MM_TEST("Drivetrain_TwoStrokePowerbandVsFourStrokeAndClutchPop") {
    const FSimConfig C2T = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    const FSimConfig C4T = MakeDefaultSimConfig(EBikeClass::FourStroke450F, EControlPreset::Pro);

    const float T2Low = SampleEngineTorqueNm(C2T.Bike, 3200.0f, 1.0f);
    const float T2High = SampleEngineTorqueNm(C2T.Bike, 7500.0f, 1.0f);
    const float T4Low = SampleEngineTorqueNm(C4T.Bike, 3200.0f, 1.0f);
    // 2T has sharper low-to-high powerband ratio than 4T
    MM_CHECK((T2High / T2Low) > (C4T.Bike.TorqueCurveNm[7] / T4Low));

    // Clutch pop delivers strong positive rear wheel torque when engine revs high
    FSimState S{};
    S.EngineRPM = 8000.0f;
    S.CurrentGear = 1;
    S.RearWheel.SpinRate = 5.0f;
    FSimInput In{};
    In.Throttle = 1.0f;
    In.Clutch = 0.0f; // Engaged
    const FDrivetrainResult Res = StepDrivetrain(C2T, S, In, 0.0f, kSimDt);
    MM_CHECK(Res.RearDriveTorqueNm > 400.0f);
}
```

- [ ] **Step 2: Run build to verify Task 3 fails before implementation**

Run:
```bash
cmake --build Plugins/MMBikeSim/build
```
Expected: FAIL with missing `TyreModel.h` and `Drivetrain.h`.

- [ ] **Step 3: Implement `TyreModel.h/.cpp` and `Drivetrain.h/.cpp`**

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/TyreModel.h`:
```cpp
#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"

namespace mm::sim {

struct FTyreForceResult {
    Vec3 ForceWorld{};
    float TyreReactionTorqueNm = 0.0f; // Opposes wheel spin (+ opposes forward spin)
    float CombinedSlipMag = 0.0f;
};

FTyreForceResult SolveTyreForces(
    const FSimConfig& Cfg,
    const FGroundHit& Hit,
    const Vec3& WheelForwardWorld,
    const Vec3& BikeUpWorld,
    const Vec3& ContactVelWorld,
    float WheelRadiusM,
    float NormalForceN,
    FWheelState& InOutWheel,
    float Dt);

} // namespace mm::sim
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/TyreModel.cpp`:
```cpp
#include "TyreModel.h"
#include <cmath>

namespace mm::sim {

static float Pacejka(float Slip, float B, float C, float E) {
    const float BX = B * Slip;
    return std::sin(C * std::atan(BX - E * (BX - std::atan(BX))));
}

FTyreForceResult SolveTyreForces(
    const FSimConfig& Cfg,
    const FGroundHit& Hit,
    const Vec3& WheelForwardWorld,
    const Vec3& BikeUpWorld,
    const Vec3& ContactVelWorld,
    float WheelRadiusM,
    float NormalForceN,
    FWheelState& InOutWheel,
    float Dt) {
    FTyreForceResult Out{};
    if (!Hit.bHit || NormalForceN <= 1e-3f) {
        return Out;
    }

    const Vec3 N = Normalize(Hit.Normal, {0.0f, 0.0f, 1.0f});
    Vec3 TLong = WheelForwardWorld - N * Dot(WheelForwardWorld, N);
    TLong = Normalize(TLong, {1.0f, 0.0f, 0.0f});
    const Vec3 TLat = Normalize(Cross(N, TLong), {0.0f, 1.0f, 0.0f}); // Points LEFT on ground plane

    const Vec3 RelVel = ContactVelWorld - Hit.SurfaceVelocity;
    const float VLong = Dot(RelVel, TLong);
    const float VLat = Dot(RelVel, TLat);

    const float WheelSurfaceSpeed = InOutWheel.SpinRate * WheelRadiusM;
    const float DenomLong = std::max({std::fabs(VLong), std::fabs(WheelSurfaceSpeed), 0.5f});
    const float KappaRaw = Clamp((WheelSurfaceSpeed - VLong) / DenomLong, -2.0f, 2.0f);
    const float AlphaRaw = std::atan2(-VLat, std::max(std::fabs(VLong), 0.5f));

    // Slip relaxation lag for progressive breakaway feel
    const float SpeedForRelax = std::max(std::fabs(VLong), 1.0f);
    const float AlphaX = Clamp((SpeedForRelax / Cfg.Tyre.RelaxLongM) * Dt, 0.0f, 1.0f);
    const float AlphaY = Clamp((SpeedForRelax / Cfg.Tyre.RelaxLatM) * Dt, 0.0f, 1.0f);
    InOutWheel.SlipLongFiltered += (KappaRaw - InOutWheel.SlipLongFiltered) * AlphaX;
    InOutWheel.SlipLatFiltered += (AlphaRaw - InOutWheel.SlipLatFiltered) * AlphaY;

    const size_t SurfIdx = static_cast<size_t>(Hit.Surface);
    const FSurfaceConfig& Surf = Cfg.Surface(Hit.Surface);
    const float WetScale = Lerp(1.0f, Surf.WetMuScale, Clamp(Hit.Wetness, 0.0f, 1.0f));
    const float MuX = Surf.DryMuLong * WetScale * Cfg.Tyre.MuScale[SurfIdx];
    const float MuY = Surf.DryMuLat * WetScale * Cfg.Tyre.MuScale[SurfIdx];

    // Load sensitivity
    const float LoadFactor = Clamp(1.0f - Cfg.Tyre.LoadSensitivity * (NormalForceN / Cfg.Tyre.LoadRefN), 0.65f, 1.10f);
    const float FzEff = NormalForceN * LoadFactor;

    const float FxMax = std::max(1.0f, MuX * FzEff);
    const float FyMax = std::max(1.0f, MuY * FzEff);

    float Fx = FxMax * Pacejka(InOutWheel.SlipLongFiltered, 10.0f, 1.55f, 0.45f);
    float Fy = FyMax * Pacejka(InOutWheel.SlipLatFiltered, 8.5f, 1.45f, 0.35f);

    // Coordinate-free camber thrust: +1 when bike tilts LEFT toward TLat -> pushes LEFT (+TLat)
    const float SinCamber = Clamp(Dot(BikeUpWorld, TLat), -0.92f, 0.92f);
    Fy += Cfg.Tyre.CamberThrustCoeff * FyMax * SinCamber;

    // Combined-slip friction ellipse saturation
    const float Nx = Fx / FxMax;
    const float Ny = Fy / FyMax;
    const float EllipseMag = std::sqrt(Nx * Nx + Ny * Ny);
    if (EllipseMag > 1.0f) {
        const float Scale = 1.0f / EllipseMag;
        Fx *= Scale;
        Fy *= Scale;
    }

    // Rolling resistance + mud/sand sinkage drag + gentle rut-trough centering
    const float DragCoeff = Surf.RollingDrag * Cfg.Tyre.DragScale[SurfIdx] + Surf.SinkageMeters * 0.45f;
    const float FDrag = (std::fabs(VLong) > 0.05f) ? (-std::copysign(DragCoeff * NormalForceN, VLong)) : 0.0f;
    const float FRutLat = -Hit.RutSlopeLateral * NormalForceN * 0.30f;

    Out.ForceWorld = TLong * (Fx + FDrag) + TLat * (Fy + FRutLat);
    Out.TyreReactionTorqueNm = Fx * WheelRadiusM;
    Out.CombinedSlipMag = std::sqrt(
        InOutWheel.SlipLongFiltered * InOutWheel.SlipLongFiltered +
        InOutWheel.SlipLatFiltered * InOutWheel.SlipLatFiltered);
    return Out;
}

} // namespace mm::sim
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Drivetrain.h`:
```cpp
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
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/Drivetrain.cpp`:
```cpp
#include "Drivetrain.h"
#include <cmath>

namespace mm::sim {

float SampleEngineTorqueNm(const FBikePhysicsConfig& Bike, float Rpm, float Throttle) {
    const float Span = std::max(100.0f, Bike.RedlineRPM - Bike.IdleRPM);
    const float Norm = Clamp((Rpm - Bike.IdleRPM) / Span, 0.0f, 1.0f);
    const float Pos = Norm * 15.0f;
    const int Idx0 = static_cast<int>(Pos);
    const int Idx1 = std::min(15, Idx0 + 1);
    const float Frac = Pos - static_cast<float>(Idx0);
    const float WOT = Lerp(Bike.TorqueCurveNm[Idx0], Bike.TorqueCurveNm[Idx1], Frac);

    if (Rpm >= Bike.RedlineRPM) {
        return -8.0f * Bike.EngineBrakingScale; // Rev limiter spark cut
    }

    const float EngBrake = -Bike.TorqueCurveNm[7] * 0.28f * Bike.EngineBrakingScale * (0.3f + 0.7f * Norm);
    return Lerp(EngBrake, WOT, Clamp(Throttle, 0.0f, 1.0f));
}

FDrivetrainResult StepDrivetrain(
    const FSimConfig& Cfg,
    FSimState& InOutState,
    const FSimInput& Input,
    float RearTyreReactionTorqueNm,
    float Dt) {
    const FBikePhysicsConfig& Bike = Cfg.Bike;
    FDrivetrainResult Out{};

    // Gearbox shift handling
    if (InOutState.ShiftTimer > 0.0f) {
        InOutState.ShiftTimer = std::max(0.0f, InOutState.ShiftTimer - Dt);
    } else {
        int8_t Shift = Input.ShiftDelta;
        if (Cfg.Assists.bAutoShift) {
            if (InOutState.EngineRPM > Bike.RedlineRPM * 0.90f && InOutState.CurrentGear < Bike.NumGears) {
                Shift = 1;
            } else if (InOutState.EngineRPM < Bike.IdleRPM + (Bike.RedlineRPM - Bike.IdleRPM) * 0.30f &&
                       InOutState.CurrentGear > 1) {
                Shift = -1;
            }
        }
        if (Shift != 0) {
            const int NextGear = std::clamp(static_cast<int>(InOutState.CurrentGear) + Shift,
                                            1, static_cast<int>(Bike.NumGears));
            if (NextGear != InOutState.CurrentGear) {
                InOutState.CurrentGear = static_cast<uint8_t>(NextGear);
                InOutState.ShiftTimer = Bike.ShiftCutSec;
            }
        }
    }

    const float GearRatio = Bike.GearRatios[std::clamp<size_t>(InOutState.CurrentGear - 1, 0, 5)];
    const float TotalRatio = GearRatio * Bike.PrimaryRatio * Bike.FinalDriveRatio;

    // Effective throttle (cut during shift; TC trims when rear slip exceeds peak)
    float EffThrottle = (InOutState.ShiftTimer > 0.0f) ? 0.0f : Clamp(Input.Throttle, 0.0f, 1.0f);
    if (Cfg.Assists.TractionControl > 0.0f && InOutState.RearWheel.bGrounded) {
        const float ExcessSlip = std::fabs(InOutState.RearWheel.SlipLongFiltered) - Cfg.Tyre.PeakSlipLong * 1.15f;
        if (ExcessSlip > 0.0f) {
            const float Trim = Clamp(ExcessSlip * 2.5f * Cfg.Assists.TractionControl, 0.0f, 0.75f);
            EffThrottle *= (1.0f - Trim);
        }
    }

    // Wet clutch engagement (1 = fully locked, 0 = disengaged)
    float ClutchEngage = 1.0f - Clamp(Input.Clutch, 0.0f, 1.0f);
    if (Cfg.Assists.bAutoClutch) {
        const float LaunchBand = Clamp((InOutState.EngineRPM - Bike.IdleRPM) / 2200.0f, 0.15f, 1.0f);
        if (EffThrottle > 0.05f && InOutState.RearWheel.SpinRate < 8.0f) {
            ClutchEngage = std::min(ClutchEngage, LaunchBand);
        } else if (InOutState.EngineRPM < Bike.IdleRPM * 1.15f && EffThrottle < 0.05f) {
            ClutchEngage = 0.0f; // Anti-stall
        }
    }
    if (InOutState.ShiftTimer > 0.0f) {
        ClutchEngage *= 0.1f;
    }

    const float OmegaEng = InOutState.EngineRPM * (kTwoPi / 60.0f);
    const float OmegaGb = InOutState.RearWheel.SpinRate * TotalRatio;
    const float SlipOmega = OmegaEng - OmegaGb;
    const float MaxClutch = Bike.ClutchMaxTorqueNm * ClutchEngage;
    const float ClutchTorqueEng = Clamp(Bike.ClutchStiffness * SlipOmega, -MaxClutch, MaxClutch);

    const float EngTorque = SampleEngineTorqueNm(Bike, InOutState.EngineRPM, EffThrottle);
    const float EngAlpha = (EngTorque - ClutchTorqueEng) / std::max(0.01f, Bike.EngineInertiaKgM2);
    const float NextOmegaEng = Clamp(OmegaEng + EngAlpha * Dt,
                                     Bike.IdleRPM * (kTwoPi / 60.0f),
                                     Bike.RedlineRPM * 1.04f * (kTwoPi / 60.0f));
    InOutState.EngineRPM = NextOmegaEng * (60.0f / kTwoPi);
    InOutState.ClutchSlip = SlipOmega;

    Out.RearDriveTorqueNm = ClutchTorqueEng * TotalRatio;

    // Independent front & rear/stunt brakes (oppose wheel rotation direction)
    const float RearBrakeInput = Clamp(Input.RearBrake, 0.0f, 1.0f);
    const float FrontBrakeInput = Clamp(Input.FrontBrake, 0.0f, 1.0f);
    Out.FrontBrakeTorqueNm = FrontBrakeInput * Bike.FrontBrakeMaxNm;
    Out.RearBrakeTorqueNm = RearBrakeInput * Bike.RearBrakeMaxNm;

    // Integrate rear & front wheel spin rates
    const float PrevRearSpin = InOutState.RearWheel.SpinRate;
    float RearBrakeSigned = 0.0f;
    if (std::fabs(PrevRearSpin) > 0.05f) {
        RearBrakeSigned = -std::copysign(Out.RearBrakeTorqueNm, PrevRearSpin);
    }
    const float NetRearTorque = Out.RearDriveTorqueNm - RearTyreReactionTorqueNm + RearBrakeSigned;
    float NewRearSpin = PrevRearSpin + (NetRearTorque / Bike.RearSusp.WheelInertiaKgM2) * Dt;
    if (RearBrakeInput > 0.1f && PrevRearSpin * NewRearSpin < 0.0f) {
        NewRearSpin = 0.0f;
    }
    InOutState.RearWheel.SpinRate = Clamp(NewRearSpin, -40.0f, 180.0f);
    Out.DeltaRearWheelSpinRadS = InOutState.RearWheel.SpinRate - PrevRearSpin;

    return Out;
}

} // namespace mm::sim
```

- [ ] **Step 4: Build and run tests to verify Task 3 passes**

Run:
```bash
cmake --build Plugins/MMBikeSim/build && ctest --test-dir Plugins/MMBikeSim/build --output-on-failure
```
Expected: `9 executed, 0 failed tests (0 assertion failures)`.

- [ ] **Step 5: Commit Task 3**

```bash
git add Plugins/MMBikeSim/CMakeLists.txt Plugins/MMBikeSim/Source/MMBikeSimCore Plugins/MMBikeSim/Source/MMBikeSimTests
git commit -m "feat(sim): add Pacejka tyre model with camber thrust and 2T/4T drivetrain"
```

---

### Task 4: Rider Body, Pre-Load Pop & Trick Physics Modifiers (`RiderBody.h/.cpp`)

**Files:**
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/RiderBody.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/RiderBody.cpp`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestRiderAndPreload.cpp`
- Modify: `Plugins/MMBikeSim/CMakeLists.txt`

- [ ] **Step 1: Add `RiderBody.cpp` and `TestRiderAndPreload.cpp` to `CMakeLists.txt` and write failing tests**

Append `Source/MMBikeSimCore/Private/RiderBody.cpp` to `MMBikeSimCore` and `Source/MMBikeSimTests/TestRiderAndPreload.cpp` to `mmbikesim_tests` in `Plugins/MMBikeSim/CMakeLists.txt`.

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestRiderAndPreload.cpp`:
```cpp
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
```

- [ ] **Step 2: Run build to verify Task 4 fails before implementation**

Run:
```bash
cmake --build Plugins/MMBikeSim/build
```
Expected: FAIL with missing `RiderBody.h`.

- [ ] **Step 3: Implement `RiderBody.h` and `RiderBody.cpp`**

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/RiderBody.h`:
```cpp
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
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/RiderBody.cpp`:
```cpp
#include "RiderBody.h"
#include <cmath>

namespace mm::sim {

FRiderStepResult StepRiderBody(
    const FSimConfig& Cfg,
    FSimState& InOutState,
    const FSimInput& Input,
    bool bAnyWheelGrounded,
    float Dt) {
    const FBikePhysicsConfig& Bike = Cfg.Bike;
    FRiderStepResult Out{};

    // 1. Trick state machine (only extends while airborne or transitioning back)
    const bool bFullGaaliAssist =
        ((InOutState.Flags & StateFlag::FullGaali) != 0) &&
        ((InOutState.Flags & StateFlag::SimPure) == 0);
    const float RecoveryMult = Bike.TrickRecoveryScale * (bFullGaaliAssist ? 1.15f : 1.0f);

    if (!bAnyWheelGrounded && Input.RequestedTrickId != 0 && Input.bHoldTrick != 0) {
        if (InOutState.ActiveTrickId == 0 || InOutState.TrickPhase < 0.05f) {
            InOutState.ActiveTrickId = Input.RequestedTrickId;
        }
    }

    Vec3 TrickOffset{};
    Vec3 TrickInertiaScale{1.0f, 1.0f, 1.0f};
    uint8_t GripMask = GripBit::FullGrip;
    uint8_t ReqLandingGrips = GripBit::AllHands | GripBit::AllFeet;

    if (const FTrickPhysicsModifier* Trick = Cfg.FindTrick(InOutState.ActiveTrickId)) {
        const bool bHoldingThis = (!bAnyWheelGrounded && Input.bHoldTrick != 0 &&
                                   Input.RequestedTrickId == InOutState.ActiveTrickId);
        if (bHoldingThis) {
            InOutState.TrickPhase = Clamp(InOutState.TrickPhase + Dt / std::max(0.05f, Trick->EnterSec), 0.0f, 1.0f);
        } else {
            InOutState.TrickPhase = Clamp(InOutState.TrickPhase - (Dt * RecoveryMult) / std::max(0.05f, Trick->RecoverSec), 0.0f, 1.0f);
            if (InOutState.TrickPhase <= 1e-4f) {
                InOutState.ActiveTrickId = 0;
            }
        }
        const float P = InOutState.TrickPhase;
        TrickOffset = Trick->RiderOffsetDelta * P;
        TrickInertiaScale = {
            Lerp(1.0f, Trick->InertiaScale.X, P),
            Lerp(1.0f, Trick->InertiaScale.Y, P),
            Lerp(1.0f, Trick->InertiaScale.Z, P)
        };
        if (P > 0.35f) {
            GripMask = Trick->ActiveGripMask;
            ReqLandingGrips = Trick->RequiredLandingGrips;
        }
    } else {
        InOutState.ActiveTrickId = 0;
        InOutState.TrickPhase = 0.0f;
    }

    InOutState.GripMask = GripMask;
    Out.bMissingLandingGrips = ((GripMask & ReqLandingGrips) != ReqLandingGrips);

    // 2. Pre-load charge & upward pop trigger (PHY-07)
    float PreloadZ = 0.0f;
    const bool bCharging = bAnyWheelGrounded && (
        (Cfg.Assists.bArcadePreloadButton && Input.bPreloadButton != 0) ||
        (!Cfg.Assists.bArcadePreloadButton && Input.RiderX < -0.55f));
    const bool bPopRequest = (
        (Cfg.Assists.bArcadePreloadButton && Input.bPreloadButton == 0 && InOutState.PreloadCharge > 0.25f) ||
        (!Cfg.Assists.bArcadePreloadButton && (Input.bPreloadFlickUp != 0 || Input.RiderX > 0.45f) && InOutState.PreloadCharge > 0.25f));

    if (bCharging) {
        InOutState.PreloadCharge = Clamp(InOutState.PreloadCharge + Dt / 0.30f, 0.0f, 1.0f);
        PreloadZ = -0.22f * InOutState.PreloadCharge;
    } else if (bPopRequest && bAnyWheelGrounded) {
        const float TotalMass = Bike.DryMassKg + Bike.RiderMassKg;
        // ~20% launch apex gain via upward vertical delta-v (~1.4 to 1.9 m/s impulse)
        const float PopDeltaV = (1.65f * InOutState.PreloadCharge) * Bike.PreloadPopBonusScale;
        Out.PreloadPopImpulseNs = TotalMass * PopDeltaV;
        Out.bPreloadPopTriggered = true;
        InOutState.PreloadCharge = 0.0f;
        PreloadZ = 0.16f;
    } else {
        InOutState.PreloadCharge = std::max(0.0f, InOutState.PreloadCharge - Dt * 2.5f);
    }

    // 3. Rider spring-damper toward target local offset (Newton's 3rd law coupling)
    const Vec3 StickOffset{
        Clamp(Input.RiderX, -1.0f, 1.0f) * 0.30f,
        Clamp(Input.RiderY, -1.0f, 1.0f) * 0.28f,
        PreloadZ
    };
    const Vec3 TargetOffset = StickOffset + TrickOffset;

    constexpr float kRiderSpring = 4200.0f;
    constexpr float kRiderDamp = 950.0f;
    constexpr float kMaxMuscularForceN = 2200.0f;

    const Vec3 ForceOnRider = ClampMagnitude(
        (TargetOffset - InOutState.RiderOffset) * kRiderSpring - InOutState.RiderVel * kRiderDamp,
        kMaxMuscularForceN);

    const Vec3 RiderAccel = ForceOnRider / std::max(30.0f, Bike.RiderMassKg);
    InOutState.RiderVel += RiderAccel * Dt;
    InOutState.RiderOffset += InOutState.RiderVel * Dt;

    Out.ReactionForceLocal = -ForceOnRider;
    const Vec3 RiderPosLocal = Bike.RiderNeutralLocal + InOutState.RiderOffset;
    Out.ReactionTorqueLocal = Cross(RiderPosLocal, Out.ReactionForceLocal);
    Out.RiderSeparationM = Length(InOutState.RiderOffset - TargetOffset);

    // 4. Effective combined CoM & parallel-axis inertia tensor
    const float TotalMass = Bike.DryMassKg + Bike.RiderMassKg;
    Out.CombinedComLocal = RiderPosLocal * (Bike.RiderMassKg / TotalMass);

    const Vec3 ScaledRiderI{
        Bike.RiderBaseInertia.X * TrickInertiaScale.X,
        Bike.RiderBaseInertia.Y * TrickInertiaScale.Y,
        Bike.RiderBaseInertia.Z * TrickInertiaScale.Z
    };
    const Mat3 BaseI = Mat3::Diagonal(Bike.ChassisInertia + ScaledRiderI);
    Out.EffectiveInertiaLocal = AddParallelAxisInertia(BaseI, Bike.RiderMassKg, RiderPosLocal - Out.CombinedComLocal);
    return Out;
}

} // namespace mm::sim
```

- [ ] **Step 4: Build and run tests to verify Task 4 passes**

Run:
```bash
cmake --build Plugins/MMBikeSim/build && ctest --test-dir Plugins/MMBikeSim/build --output-on-failure
```
Expected: `11 executed, 0 failed tests (0 assertion failures)`.

- [ ] **Step 5: Commit Task 4**

```bash
git add Plugins/MMBikeSim/CMakeLists.txt Plugins/MMBikeSim/Source/MMBikeSimCore Plugins/MMBikeSim/Source/MMBikeSimTests
git commit -m "feat(sim): add coupled rider body, pre-load pop, and trick inertia/grip modifiers"
```

---

### Task 5: Full 240 Hz `BikeSimulator` Integration & `FRollbackBuffer` (`BikeSimulator.h/.cpp`)

**Files:**
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/BikeSimulator.h`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/BikeSimulator.cpp`
- Create: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestFullSimAndGates.cpp`
- Modify: `Plugins/MMBikeSim/CMakeLists.txt`

- [ ] **Step 1: Wire `BikeSimulator.cpp` and `TestFullSimAndGates.cpp` into `CMakeLists.txt`, and write failing tests for core full-sim behaviors**

Create `Plugins/MMBikeSim/Source/MMBikeSimTests/TestFullSimAndGates.cpp` with initial integration tests (we expand to all 8 gates in Task 6):
```cpp
#include "TestHarness.h"
#include "TestTerrains.h"
#include "BikeSimulator.h"

using namespace mm::sim;
using namespace mm::test;

MM_TEST("BikeSim_IdleSettlesStablyOnFlatGround") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FlatTerrain Terrain{};
    FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 0.52f}, Quat::Identity(), Cfg);
    FSimInput In{};

    for (int i = 0; i < 480; ++i) {
        BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
    }

    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(S.FrontWheel.bGrounded == 1);
    MM_CHECK(S.RearWheel.bGrounded == 1);
    MM_CHECK(S.Position.Z > 0.35f && S.Position.Z < 0.75f);
    MM_CHECK(Length(S.LinearVel) < 0.5f);
}

MM_TEST("BikeSim_AirGyroThrottleLiftsNoseAndBrakeDropsNose") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    FlatTerrain Terrain{};
    Terrain.HeightZ = -500.0f; // Pure mid-air test

    FSimState SRev = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), Cfg);
    SRev.RearWheel.SpinRate = 10.0f;
    SRev.EngineRPM = 8500.0f;
    FSimInput InRev{}; InRev.Throttle = 1.0f;

    FSimState SBrake = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), Cfg);
    SBrake.RearWheel.SpinRate = 90.0f;
    FSimInput InBrake{}; InBrake.RearBrake = 1.0f;

    for (int i = 0; i < 60; ++i) {
        BikeSimulator::Step(SRev, InRev, Cfg, Terrain, kSimDt);
        BikeSimulator::Step(SBrake, InBrake, Cfg, Terrain, kSimDt);
    }

    // +Y pitch is nose-down, -Y pitch is nose-up
    MM_CHECK(SRev.AngularVel.Y < -0.05f);   // Panic rev pitches nose UP
    MM_CHECK(SBrake.AngularVel.Y > 0.05f);  // Brake tap pitches nose DOWN
}
```

- [ ] **Step 2: Run build to verify Task 5 fails before `BikeSimulator.h/.cpp` exist**

Run:
```bash
cmake --build Plugins/MMBikeSim/build
```
Expected: FAIL with missing `BikeSimulator.h`.

- [ ] **Step 3: Implement `BikeSimulator.h` and `BikeSimulator.cpp`**

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Public/BikeSimulator.h`:
```cpp
#pragma once

#include "SimConfig.h"
#include "TerrainQuery.h"
#include <array>

namespace mm::sim {

class BikeSimulator {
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
```

Create `Plugins/MMBikeSim/Source/MMBikeSimCore/Private/BikeSimulator.cpp`:
```cpp
#include "BikeSimulator.h"
#include "Drivetrain.h"
#include "RiderBody.h"
#include "Suspension.h"
#include "TyreModel.h"
#include <cmath>

namespace mm::sim {

FSimState BikeSimulator::MakeInitialState(const Vec3& Pos, const Quat& Orient, const FSimConfig& Cfg) {
    FSimState S{};
    S.Position = Pos;
    S.Orientation = Orient.Normalized();
    S.EngineRPM = Cfg.Bike.IdleRPM;
    S.CurrentGear = 1;
    S.GripMask = GripBit::FullGrip;
    return S;
}

FSimStepEvents BikeSimulator::Step(
    FSimState& State,
    const FSimInput& RawInput,
    const FSimConfig& Cfg,
    const ITerrainQuery& Terrain,
    float Dt) {
    FSimStepEvents Events{};
    ++State.Tick;

    const FBikePhysicsConfig& Bike = Cfg.Bike;
    const float TotalMass = Bike.DryMassKg + Bike.RiderMassKg;
    if (State.LandingCooldown > 0.0f) {
        State.LandingCooldown = std::max(0.0f, State.LandingCooldown - Dt);
    }

    // 1. Input & Assist Pre-Processing
    FSimInput Input = RawInput;
    Input.SteerLean = Clamp(Input.SteerLean, -1.0f, 1.0f);
    Input.RiderX = Clamp(Input.RiderX, -1.0f, 1.0f);
    Input.RiderY = Clamp(Input.RiderY, -1.0f, 1.0f);
    Input.Throttle = Clamp(Input.Throttle, 0.0f, 1.0f);
    Input.FrontBrake = Clamp(Input.FrontBrake, 0.0f, 1.0f);
    Input.RearBrake = Clamp(Input.RearBrake, 0.0f, 1.0f);
    Input.Clutch = Clamp(Input.Clutch, 0.0f, 1.0f);

    const bool bWasGrounded = (State.FrontWheel.bGrounded != 0) || (State.RearWheel.bGrounded != 0);
    if (Cfg.Assists.bOneStickRider) {
        Input.RiderY = -Input.SteerLean * 0.75f;
        Input.RiderX = Clamp((Input.Throttle - Input.FrontBrake) * 0.5f, -0.7f, 0.7f);
    }

    // 2. Rider Body, Pre-load & Trick Update
    const FRiderStepResult Rider = StepRiderBody(Cfg, State, Input, bWasGrounded, Dt);

    // 3. Wheel & Suspension Queries
    const FSuspensionQueryResult FrontS = SolveSuspensionEnd(
        Bike.FrontSusp, State.Position, State.Orientation, State.LinearVel, State.AngularVel,
        State.FrontWheel, Terrain, Dt);
    const FSuspensionQueryResult RearS = SolveSuspensionEnd(
        Bike.RearSusp, State.Position, State.Orientation, State.LinearVel, State.AngularVel,
        State.RearWheel, Terrain, Dt);

    const bool bAnyGrounded = FrontS.bGrounded || RearS.bGrounded;
    const bool bBothGrounded = FrontS.bGrounded && RearS.bGrounded;
    Events.FrontNormalLoadN = FrontS.NormalForceN;
    Events.RearNormalLoadN = RearS.NormalForceN;

    const Vec3 BikeFwd = State.Orientation.Forward();
    const Vec3 BikeLeft = State.Orientation.Left();
    const Vec3 BikeUp = State.Orientation.Up();

    Vec3 SurfaceNormal{0.0f, 0.0f, 1.0f};
    if (bBothGrounded) {
        SurfaceNormal = Normalize(FrontS.Hit.Normal + RearS.Hit.Normal, {0.0f, 0.0f, 1.0f});
    } else if (FrontS.bGrounded) {
        SurfaceNormal = FrontS.Hit.Normal;
    } else if (RearS.bGrounded) {
        SurfaceNormal = RearS.Hit.Normal;
    }

    // Wall-ride detection (surface tilted > 55 deg from flat)
    if (bAnyGrounded && SurfaceNormal.Z < 0.57f) {
        State.Flags |= StateFlag::WallRiding;
        Events.bWallRideActive = true;
    } else {
        State.Flags &= ~StateFlag::WallRiding;
    }

    // 4. Compute wheel steer direction & contact patch velocities
    const float Speed = Length(State.LinearVel);
    const float SpeedSteerScale = Clamp(1.0f - Speed / 32.0f, 0.22f, 1.0f);
    const float DesiredSteer = -Input.SteerLean * (24.0f * kDegToRad) * SpeedSteerScale;
    const float CounterSteer = -State.RearWheel.SlipLatFiltered * 0.45f;
    State.FrontWheel.SteerAngle = Clamp(DesiredSteer + CounterSteer, -35.0f * kDegToRad, 35.0f * kDegToRad);

    const Quat FrontSteerQ = Quat::FromAxisAngle(BikeUp, State.FrontWheel.SteerAngle);
    const Vec3 FrontWheelFwd = FrontSteerQ.Rotate(BikeFwd);

    const Vec3 ComWorld = State.Position + State.Orientation.Rotate(Rider.CombinedComLocal);
    const Vec3 RFront = FrontS.ContactPointWorld - ComWorld;
    const Vec3 RRear = RearS.ContactPointWorld - ComWorld;
    const Vec3 VFrontContact = State.LinearVel + Cross(State.AngularVel, RFront);
    const Vec3 VRearContact = State.LinearVel + Cross(State.AngularVel, RRear);

    // 5. Tyre Forces & Drivetrain
    const FTyreForceResult FrontTyre = SolveTyreForces(
        Cfg, FrontS.Hit, FrontWheelFwd, BikeUp, VFrontContact,
        Bike.FrontSusp.WheelRadiusM, FrontS.NormalForceN, State.FrontWheel, Dt);
    const FTyreForceResult RearTyre = SolveTyreForces(
        Cfg, RearS.Hit, BikeFwd, BikeUp, VRearContact,
        Bike.RearSusp.WheelRadiusM, RearS.NormalForceN, State.RearWheel, Dt);

    Events.MaxWheelSlip = std::max(FrontTyre.CombinedSlipMag, RearTyre.CombinedSlipMag);

    const FDrivetrainResult Drive = StepDrivetrain(Cfg, State, Input, RearTyre.TyreReactionTorqueNm, Dt);

    // Update front wheel spin from ground rolling & front brake
    if (FrontS.bGrounded) {
        const float FrontBrakeSigned = (std::fabs(State.FrontWheel.SpinRate) > 0.05f)
            ? -std::copysign(Drive.FrontBrakeTorqueNm, State.FrontWheel.SpinRate)
            : 0.0f;
        const float NetFrontT = -FrontTyre.TyreReactionTorqueNm + FrontBrakeSigned;
        State.FrontWheel.SpinRate = Clamp(
            State.FrontWheel.SpinRate + (NetFrontT / Bike.FrontSusp.WheelInertiaKgM2) * Dt, -40.0f, 180.0f);
    } else if (Input.FrontBrake > 0.05f) {
        const float BrakeDecel = (Drive.FrontBrakeTorqueNm / Bike.FrontSusp.WheelInertiaKgM2) * Dt;
        if (std::fabs(State.FrontWheel.SpinRate) <= BrakeDecel) State.FrontWheel.SpinRate = 0.0f;
        else State.FrontWheel.SpinRate -= std::copysign(BrakeDecel, State.FrontWheel.SpinRate);
    }

    // 6. Accumulate World Forces & Torques
    Vec3 ForceWorld{0.0f, 0.0f, -TotalMass * kGravity};
    Vec3 TorqueWorld{};

    // Rider coupling forces
    ForceWorld += State.Orientation.Rotate(Rider.ReactionForceLocal);
    TorqueWorld += State.Orientation.Rotate(Rider.ReactionTorqueLocal);

    // Suspension normal + tyre forces at wheel contact points
    if (FrontS.bGrounded) {
        const Vec3 F = FrontS.Hit.Normal * FrontS.NormalForceN + FrontTyre.ForceWorld;
        ForceWorld += F;
        TorqueWorld += Cross(RFront, F);
    }
    if (RearS.bGrounded) {
        const Vec3 F = RearS.Hit.Normal * RearS.NormalForceN + RearTyre.ForceWorld;
        ForceWorld += F;
        TorqueWorld += Cross(RRear, F);
    }

    // Pre-load launch impulse (applied cleanly along surface normal)
    if (Rider.bPreloadPopTriggered && bAnyGrounded) {
        State.LinearVel += SurfaceNormal * (Rider.PreloadPopImpulseNs / TotalMass);
        Events.bPreloadPopped = true;
    }

    // Ground stabilization (lean PD relative to surface normal) vs. Airborne control & gyro
    const Vec3 OmegaLocal = State.Orientation.Unrotate(State.AngularVel);
    Vec3 ControlTorqueLocal{};

    if (bAnyGrounded) {
        Vec3 FwdProj = Normalize(BikeFwd - SurfaceNormal * Dot(BikeFwd, SurfaceNormal), BikeFwd);
        Vec3 SurfLeft = Normalize(Cross(SurfaceNormal, FwdProj), BikeLeft);
        const float CurrentRoll = std::atan2(-Dot(BikeUp, SurfLeft), Dot(BikeUp, SurfaceNormal));

        // On vertical walls, hold upright against wall normal; otherwise lean with stick
        const float WallModeScale = ((State.Flags & StateFlag::WallRiding) != 0) ? 0.25f : 1.0f;
        const float SpeedLeanFactor = Clamp(Speed / 7.0f, 0.15f, 1.0f);
        const float TargetRoll = Input.SteerLean * Bike.MaxLeanRad * SpeedLeanFactor * WallModeScale;

        const float KpRoll = Lerp(950.0f, 1750.0f, Cfg.Assists.StabilityAssist);
        const float KdRoll = Lerp(160.0f, 340.0f, Cfg.Assists.StabilityAssist);
        ControlTorqueLocal.X = KpRoll * (TargetRoll - CurrentRoll) - KdRoll * OmegaLocal.X;

        // Scrub detection when leaned hard at speed
        if (std::fabs(CurrentRoll) > 32.0f * kDegToRad && Speed > 12.0f) {
            State.Flags |= StateFlag::Scrubbing;
            Events.bScrubDetected = true;
        } else {
            State.Flags &= ~StateFlag::Scrubbing;
        }

        // Yaw turning torque proportional to lean & speed (for responsive berm carving)
        const float DesiredYawRate = -TargetRoll * Clamp(Speed / 9.0f, 0.2f, 1.6f) * 1.1f;
        ControlTorqueLocal.Z = 220.0f * (DesiredYawRate - OmegaLocal.Z);

        // Single-wheel balance band for wheelies/manuals/stoppies
        if (!bBothGrounded) {
            const float BandRad = Cfg.Assists.WheelieBandDeg * kDegToRad;
            const float PitchRad = std::asin(Clamp(-Dot(BikeFwd, SurfaceNormal), -1.0f, 1.0f));
            const float TargetPitch = -22.0f * kDegToRad; // Wheelie sweet spot
            if (RearS.bGrounded && std::fabs(PitchRad - TargetPitch) < BandRad) {
                ControlTorqueLocal.Y += -95.0f * OmegaLocal.Y;
            }
            // Rider pitch input helps initiate / hold wheelies
            ControlTorqueLocal.Y += Input.RiderX * 140.0f;
        } else {
            // Mild pitch damping when both wheels planted
            ControlTorqueLocal.Y += -35.0f * OmegaLocal.Y;
        }
    } else {
        // Airborne control: rider rotates bike via inertia-scaled torques
        ControlTorqueLocal.X = Input.SteerLean * Bike.AirRollTorqueNm - 20.0f * OmegaLocal.X;
        ControlTorqueLocal.Y = Input.RiderX * Bike.AirPitchTorqueNm - 18.0f * OmegaLocal.Y;
        ControlTorqueLocal.Z = (-Input.SteerLean * 0.6f + Input.RiderY * 0.7f) * Bike.AirYawTorqueNm - 16.0f * OmegaLocal.Z;

        // Wheel gyroscopic pitch reaction (PHY-08): +dOmega_wheel -> -pitch (nose UP)
        const float GyroTorqueY = -(Bike.RearSusp.WheelInertiaKgM2 * Drive.DeltaRearWheelSpinRadS) / Dt;
        ControlTorqueLocal.Y += Clamp(GyroTorqueY * 2.2f, -320.0f, 320.0f);

        // Landing assist gentle leveling when player releases tricks/pitch near touchdown
        if (Cfg.Assists.LandingAssist > 0.0f && State.ActiveTrickId == 0 && State.LinearVel.Z < -1.5f) {
            const float RollErr = std::atan2(-BikeUp.Y, std::max(0.1f, BikeUp.Z));
            ControlTorqueLocal.X += -RollErr * 180.0f * Cfg.Assists.LandingAssist;
        }
    }
    TorqueWorld += State.Orientation.Rotate(ControlTorqueLocal);

    // 7. Quadratic Aerodynamic Drag & Sahyadri Wall Map-Edge Launch (WLD-11)
    if (Speed > 0.1f) {
        const float AirDensity = 1.18f;
        const float DragMag = 0.5f * AirDensity * Bike.AeroDragCoeff * Speed * Speed;
        ForceWorld -= (State.LinearVel / Speed) * DragMag;
    }

    Vec3 LaunchVel{};
    if (Terrain.IsInSahyadriLaunchZone(State.Position, LaunchVel)) {
        State.LinearVel = LaunchVel;
        State.Flags |= StateFlag::Bailed;
        Events.bBailedThisStep = true;
        Events.bSahyadriLaunched = true;
    }

    // 8. Symplectic Euler Integration with gyroscopic term
    State.LinearVel += (ForceWorld / TotalMass) * Dt;
    State.Position += State.LinearVel * Dt;

    const Vec3 TorqueLocal = State.Orientation.Unrotate(TorqueWorld);
    const Vec3 IOmega = Rider.EffectiveInertiaLocal.Mul(OmegaLocal);
    const Vec3 GyroLocal = Cross(OmegaLocal, IOmega);
    const Vec3 AngAccelLocal = Rider.EffectiveInertiaLocal.Inverse().Mul(TorqueLocal - GyroLocal);
    const Vec3 NextOmegaLocal = OmegaLocal + AngAccelLocal * Dt;
    State.AngularVel = State.Orientation.Rotate(NextOmegaLocal);
    State.Orientation = IntegrateQuatWorldAngVel(State.Orientation, State.AngularVel, Dt);

    // 9. Air-time tracking, Landing Quality Grading (STN-04) & Bail Detection (PHY-13)
    const float TotalNormalN = FrontS.NormalForceN + RearS.NormalForceN;
    State.LastNormalLoadN = TotalNormalN;

    if (!bAnyGrounded) {
        State.AirTime += Dt;
    } else {
        if (!bWasGrounded && State.AirTime >= 0.25f && State.LandingCooldown <= 0.0f) {
            const Vec3 FwdNew = State.Orientation.Forward();
            const Vec3 UpNew = State.Orientation.Up();
            const float AlignDot = Clamp(Dot(UpNew, SurfaceNormal), -1.0f, 1.0f);
            const float TiltDeg = std::acos(AlignDot) * kRadToDeg;

            const Vec3 VelTangent = State.LinearVel - SurfaceNormal * Dot(State.LinearVel, SurfaceNormal);
            const float VelTanLen = Length(VelTangent);
            float YawErrDeg = 0.0f;
            if (VelTanLen > 2.0f) {
                const Vec3 FwdTan = Normalize(FwdNew - SurfaceNormal * Dot(FwdNew, SurfaceNormal), FwdNew);
                YawErrDeg = std::acos(Clamp(Dot(FwdTan, VelTangent / VelTanLen), -1.0f, 1.0f)) * kRadToDeg;
            }

            const bool bFlowBonus = ((State.Flags & StateFlag::FullGaali) != 0) &&
                                    ((State.Flags & StateFlag::SimPure) == 0);
            const float BonusDeg = bFlowBonus ? 3.0f : 0.0f;

            Events.PeakLandingImpulseN = TotalNormalN;
            if (Rider.bMissingLandingGrips || TiltDeg > (38.0f + BonusDeg) || YawErrDeg > 45.0f || TotalNormalN > 28000.0f) {
                Events.LandingGrade = ELandingGrade::Bail;
                Events.bBailedThisStep = true;
                State.Flags |= StateFlag::Bailed;
            } else if (TiltDeg <= (14.0f + BonusDeg) && YawErrDeg <= 14.0f) {
                Events.LandingGrade = ELandingGrade::Perfect;
            } else if (TiltDeg <= (24.0f + BonusDeg) && YawErrDeg <= 26.0f) {
                Events.LandingGrade = ELandingGrade::Good;
            } else {
                Events.LandingGrade = ELandingGrade::SketchySave;
            }
            State.LandingCooldown = 0.20f;
        }
        State.AirTime = 0.0f;
    }

    // Grounded tip-over bail check (ignored during wall-rides relative to wall normal)
    if (bAnyGrounded && Dot(State.Orientation.Up(), SurfaceNormal) < 0.25f) {
        State.Flags |= StateFlag::Bailed;
        Events.bBailedThisStep = true;
    }

    return Events;
}

} // namespace mm::sim
```

- [ ] **Step 4: Build and run tests to verify Task 5 passes**

Run:
```bash
cmake --build Plugins/MMBikeSim/build && ctest --test-dir Plugins/MMBikeSim/build --output-on-failure
```
Expected: `13 executed, 0 failed tests (0 assertion failures)`.

- [ ] **Step 5: Commit Task 5**

```bash
git add Plugins/MMBikeSim/CMakeLists.txt Plugins/MMBikeSim/Source/MMBikeSimCore Plugins/MMBikeSim/Source/MMBikeSimTests
git commit -m "feat(sim): implement full 240Hz BikeSimulator step and rollback buffer"
```

---

### Task 6: All 8 Phase 0 Spec Verification Gates & Microbenchmark (`TestFullSimAndGates.cpp`)

**Files:**
- Modify: `Plugins/MMBikeSim/Source/MMBikeSimTests/TestFullSimAndGates.cpp`

- [ ] **Step 1: Add all 8 Phase 0 verification gates from `docs/PHYSICS_SPEC.md §9.1` to `TestFullSimAndGates.cpp`**

Append these 8 tests to `Plugins/MMBikeSim/Source/MMBikeSimTests/TestFullSimAndGates.cpp`:
```cpp
#include <algorithm>
#include <chrono>
#include <vector>

MM_TEST("Gate1_AccelAndGearCurves_AllClasses") {
    auto RunAccel = [](EBikeClass Class, ESurfaceType Surf) {
        FSimConfig Cfg = MakeDefaultSimConfig(Class, EControlPreset::Pro);
        Cfg.Assists.bAutoClutch = true;
        Cfg.Assists.bAutoShift = true;
        FlatTerrain Terrain{};
        Terrain.Surface = Surf;
        FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
        FSimInput In{}; In.Throttle = 1.0f;
        for (int i = 0; i < 240 * 4; ++i) { // 4 seconds WOT
            BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
        }
        return S;
    };

    const FSimState Retro = RunAccel(EBikeClass::Retro2TScrambler, ESurfaceType::Tarmac);
    const FSimState B450 = RunAccel(EBikeClass::FourStroke450F, ESurfaceType::Tarmac);
    const FSimState B450Dirt = RunAccel(EBikeClass::FourStroke450F, ESurfaceType::DryLaterite);

    MM_CHECK((Retro.Flags & StateFlag::Bailed) == 0);
    MM_CHECK((B450.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(B450.LinearVel.X > Retro.LinearVel.X + 4.0f);  // 450F clearly faster than starter
    MM_CHECK(B450.LinearVel.X > 20.0f);                      // > 72 km/h in 4s
    MM_CHECK(B450.CurrentGear >= 2);
    MM_CHECK(B450Dirt.LinearVel.X > 16.0f);
}

MM_TEST("Gate2_HeavyLandingAndBumpStopNoPogo") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    FlatTerrain Terrain{};
    FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 3.5f}, Quat::Identity(), Cfg);
    S.LinearVel = {22.0f, 0.0f, 0.0f};
    S.FrontWheel.SpinRate = 22.0f / Cfg.Bike.FrontSusp.WheelRadiusM;
    S.RearWheel.SpinRate = 22.0f / Cfg.Bike.RearSusp.WheelRadiusM;

    FSimInput In{};
    bool bTouched = false;
    bool bReboundedAirborne = false;
    ELandingGrade SeenGrade = ELandingGrade::None;

    for (int i = 0; i < 240 * 3; ++i) {
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
        if (Ev.LandingGrade != ELandingGrade::None) SeenGrade = Ev.LandingGrade;
        const bool Grounded = (S.FrontWheel.bGrounded != 0) || (S.RearWheel.bGrounded != 0);
        if (Grounded) bTouched = true;
        else if (bTouched) bReboundedAirborne = true;
    }

    MM_CHECK(bTouched);
    MM_CHECK(!bReboundedAirborne);
    MM_CHECK(SeenGrade == ELandingGrade::Perfect || SeenGrade == ELandingGrade::Good);
    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
}

MM_TEST("Gate3_PreloadPopIncreasesRampApex") {
    auto LaunchJump = [](bool bUsePreload) {
        FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
        Cfg.Assists.bAutoClutch = true;
        Cfg.Assists.bAutoShift = true;
        JumpRampTerrain Terrain{};
        FSimState S = BikeSimulator::MakeInitialState({0.0f, 0.0f, 0.50f}, Quat::Identity(), Cfg);
        S.LinearVel = {18.0f, 0.0f, 0.0f};
        S.RearWheel.SpinRate = 18.0f / Cfg.Bike.RearSusp.WheelRadiusM;
        S.FrontWheel.SpinRate = 18.0f / Cfg.Bike.FrontSusp.WheelRadiusM;

        float MaxZ = 0.0f;
        for (int i = 0; i < 240 * 4; ++i) {
            FSimInput In{};
            In.Throttle = (S.Position.X < Terrain.RampEndX) ? 0.65f : 0.0f;
            if (bUsePreload) {
                if (S.Position.X >= 27.0f && S.Position.X < 33.5f) {
                    In.RiderX = -0.95f; // Crouch to charge preload on ramp face
                } else if (S.Position.X >= 33.5f && S.Position.X <= 35.2f) {
                    In.RiderX = 0.85f;
                    In.bPreloadFlickUp = 1; // Pop right at the lip
                }
            }
            BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
            if (S.Position.Z > MaxZ) MaxZ = S.Position.Z;
        }
        return MaxZ;
    };

    const float ApexNoPop = LaunchJump(false);
    const float ApexPop = LaunchJump(true);
    MM_CHECK(ApexNoPop > 3.5f);
    MM_CHECK(ApexPop > ApexNoPop * 1.12f);
}

MM_TEST("Gate4_BermDriftSmoothSlipNoNaN") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    Cfg.Assists.bAutoShift = true;
    FlatTerrain Terrain{};
    Terrain.Surface = ESurfaceType::DryLaterite;

    FSimState S = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
    S.LinearVel = {14.0f, 0.0f, 0.0f};
    S.RearWheel.SpinRate = 14.0f / Cfg.Bike.RearSusp.WheelRadiusM;
    S.FrontWheel.SpinRate = 14.0f / Cfg.Bike.FrontSusp.WheelRadiusM;

    float MaxSlip = 0.0f;
    for (int i = 0; i < 240 * 3; ++i) {
        FSimInput In{};
        In.SteerLean = 0.65f; // Lean into sustained right turn
        In.Throttle = 0.85f;
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Terrain, kSimDt);
        MaxSlip = std::max(MaxSlip, Ev.MaxWheelSlip);
        MM_CHECK(std::isfinite(S.Position.X) && std::isfinite(S.Position.Y) && std::isfinite(S.Position.Z));
    }

    MM_CHECK((S.Flags & StateFlag::Bailed) == 0);
    MM_CHECK(MaxSlip > 0.05f);
    MM_CHECK(S.Position.Y < -4.0f); // Turned right (-Y)
}

MM_TEST("Gate5_SavuBaaviVerticalCylinderWallRide") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::TwoStroke250, EControlPreset::Pro, ETyreCompound::StreetStunt);
    Cfg.Assists.bAutoClutch = true;
    Cfg.Assists.bAutoShift = true;
    VerticalCylinderTerrain Barrel{};
    Barrel.RadiusM = 6.0f;

    // Start riding horizontally CCW along inner wall at (R - 0.50, 0, 4.0):
    // Forward = +Y, Up = -X (radially inward), Left = -Z (right-handed: Up x Forward = -Z)
    // Quat rotating +X->+Y, +Y->-Z, +Z->-X: yaw +90 then roll -90
    const Quat QWall = (Quat::FromAxisAngle({0, 0, 1}, kPi * 0.5f) *
                        Quat::FromAxisAngle({1, 0, 0}, -kPi * 0.5f)).Normalized();
    FSimState S = BikeSimulator::MakeInitialState({Barrel.RadiusM - 0.50f, 0.0f, 4.0f}, QWall, Cfg);
    const float SpeedMs = 35.0f / 3.6f; // 35 km/h (~9.72 m/s > ~30 km/h critical speed)
    S.LinearVel = {0.0f, SpeedMs, 0.0f};
    S.RearWheel.SpinRate = SpeedMs / Cfg.Bike.RearSusp.WheelRadiusM;
    S.FrontWheel.SpinRate = SpeedMs / Cfg.Bike.FrontSusp.WheelRadiusM;

    float AccumulatedAngle = 0.0f;
    float PrevTheta = std::atan2(S.Position.Y, S.Position.X);
    int WallTicks = 0;

    for (int i = 0; i < 240 * 14; ++i) { // ~14 seconds (~3.5+ revolutions)
        FSimInput In{};
        const float CurSpeed = Length(S.LinearVel);
        In.Throttle = (CurSpeed < 12.5f) ? 0.65f : 0.25f;
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Barrel, kSimDt);
        if (Ev.bWallRideActive && (Ev.FrontNormalLoadN + Ev.RearNormalLoadN) > 500.0f) {
            ++WallTicks;
        }
        const float Theta = std::atan2(S.Position.Y, S.Position.X);
        float DTheta = Theta - PrevTheta;
        if (DTheta < -kPi) DTheta += kTwoPi;
        if (DTheta > kPi) DTheta -= kTwoPi;
        AccumulatedAngle += DTheta;
        PrevTheta = Theta;
    }

    MM_CHECK(AccumulatedAngle >= 3.0f * kTwoPi); // >= 3 full revolutions on vertical wood wall
    MM_CHECK(WallTicks > 240 * 10);
    MM_CHECK(S.Position.Z > 0.5f);               // Did not slide down to floor
}

MM_TEST("Gate6_TrickInertiaSpeedupAndUngrippedLandingBail") {
    const FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FreestyleSpec, EControlPreset::Pro);
    FlatTerrain HighAir{}; HighAir.HeightZ = -500.0f;

    auto RunFlipRate = [&](uint16_t TrickId) {
        FSimState S = BikeSimulator::MakeInitialState({0, 0, 20}, Quat::Identity(), Cfg);
        FSimInput In{};
        In.RiderX = -1.0f; // Pitch nose up (backflip)
        In.RequestedTrickId = TrickId;
        In.bHoldTrick = (TrickId != 0) ? 1 : 0;
        for (int i = 0; i < 120; ++i) {
            BikeSimulator::Step(S, In, Cfg, HighAir, kSimDt);
        }
        return std::fabs(S.AngularVel.Y);
    };

    const float NeutralFlipRate = RunFlipRate(0);
    const float TuckedFlipRate = RunFlipRate(1); // BackflipTuck
    MM_CHECK(TuckedFlipRate > NeutralFlipRate * 1.15f);

    // Landing while holding Namaskara (hands off bars) must bail
    FlatTerrain Ground{};
    FSimState S = BikeSimulator::MakeInitialState({0, 0, 2.5f}, Quat::Identity(), Cfg);
    S.AirTime = 0.5f;
    S.LinearVel = {10.0f, 0.0f, -3.0f};
    FSimInput In{};
    In.RequestedTrickId = 3; // Namaskara
    In.bHoldTrick = 1;
    bool bBailed = false;
    for (int i = 0; i < 180; ++i) {
        const auto Ev = BikeSimulator::Step(S, In, Cfg, Ground, kSimDt);
        if (Ev.bBailedThisStep) { bBailed = true; break; }
    }
    MM_CHECK(bBailed);
}

MM_TEST("Gate7_RollbackConsistency25Ticks") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    FlatTerrain Terrain{};

    FSimState Cont = BikeSimulator::MakeInitialState({0, 0, 0.50f}, Quat::Identity(), Cfg);
    FRollbackBuffer<128> Buf{};

    for (int i = 0; i < 60; ++i) {
        FSimInput In{};
        In.Throttle = 0.8f;
        In.SteerLean = (i > 20) ? 0.4f : 0.0f;
        Buf.Push(Cont, In);
        BikeSimulator::Step(Cont, In, Cfg, Terrain, kSimDt);
    }

    FSimState Snap{};
    FSimInput DummyIn{};
    MM_CHECK(Buf.TryGet(Cont.Tick - 25, Snap, DummyIn));

    const FSimState Replayed = Buf.Reconcile(Snap, Cfg, Terrain, kSimDt);
    MM_CHECK(Length(Replayed.Position - Cont.Position) < 1e-4f);
    MM_CHECK(std::fabs(QuatDot(Replayed.Orientation, Cont.Orientation)) > 0.999999f);
}

MM_TEST("Gate8_MicrobenchmarkP99Under150Microseconds") {
    FSimConfig Cfg = MakeDefaultSimConfig(EBikeClass::FourStroke250F, EControlPreset::Pro);
    Cfg.Assists.bAutoClutch = true;
    FlatTerrain Terrain{};

    std::array<FSimState, 4> Bikes{};
    for (size_t i = 0; i < 4; ++i) {
        Bikes[i] = BikeSimulator::MakeInitialState({static_cast<float>(i) * 3.0f, 0.0f, 0.50f}, Quat::Identity(), Cfg);
    }
    FSimInput In{}; In.Throttle = 0.7f; In.SteerLean = 0.25f;

    constexpr int Steps = 10000;
    std::vector<double> SamplesUs;
    SamplesUs.reserve(Steps);

    for (int s = 0; s < Steps; ++s) {
        const auto T0 = std::chrono::steady_clock::now();
        for (auto& B : Bikes) {
            BikeSimulator::Step(B, In, Cfg, Terrain, kSimDt);
        }
        const auto T1 = std::chrono::steady_clock::now();
        const double UsPerBike = std::chrono::duration<double, std::micro>(T1 - T0).count() / 4.0;
        SamplesUs.push_back(UsPerBike);
    }

    std::sort(SamplesUs.begin(), SamplesUs.end());
    const double P99Us = SamplesUs[static_cast<size_t>(Steps * 0.99)];
    std::printf("  [PERF] MMBikeSimCore p99 = %.2f us / bike / step (budget <= 150.00 us)\n", P99Us);
    MM_CHECK(P99Us <= 150.0);
}
```

- [ ] **Step 2: Build in Release mode and run all 8 gates + unit tests**

Run:
```bash
cmake -S Plugins/MMBikeSim -B Plugins/MMBikeSim/build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build Plugins/MMBikeSim/build && ctest --test-dir Plugins/MMBikeSim/build --output-on-failure -V
```
Expected: All 21 tests pass (`0 failed tests`), including Gate 5 (*Savu Baavi* ≥ 3 revolutions) and Gate 8 (`p99 <= 150.0 us / bike / step`).

- [ ] **Step 3: Tune any physics constants cleanly if a gate exposes a real physical edge case, then re-verify**

If any physical gate reveals an edge case (e.g. *Savu Baavi* initial wall orientation quaternion or ramp pop window timing), adjust the tuning parameter or math cleanly in the owning module, re-run the full CTest suite until all 21 tests pass with zero warnings.

- [ ] **Step 4: Commit Task 6**

```bash
git add Plugins/MMBikeSim/Source/MMBikeSimTests/TestFullSimAndGates.cpp Plugins/MMBikeSim/Source/MMBikeSimCore
git commit -m "test(sim): add all 8 Phase 0 physics verification gates and p99 microbenchmark"
```

---

## Self-Review Checklist (Completed)

1. **Spec Coverage:**
   - `PHY-01` (240 Hz fixed step, engine-agnostic): Tasks 1 & 5
   - `PHY-02`, `PHY-07`, `STN-01` (coupled rider body, pre-load pop, trick CoM/inertia/grip): Task 4 & Gate 3 & Gate 6
   - `PHY-04` (5-ray arc probe, rising-rate spring, hydraulic bump-stop, asymmetric damping, clickers): Task 2 & Gate 2
   - `PHY-05`, `PHY-10`, `PHY-12` (Pacejka + camber thrust + friction ellipse + relaxation + 13 Malnad surfaces + wetness + 4 tyre compounds): Task 3 & Gate 4 & Gate 5
   - `PHY-06`, `PHY-16` (2T vs 4T torque curves, wet clutch, gearbox, independent brakes, 6 bike presets): Task 1, Task 3 & Gate 1
   - `PHY-08`, `PHY-09`, `PHY-13`, `PHY-14`, `STN-04`, `STN-08`, `WLD-11` (air gyro pitch, scrub, wall-ride, landing grading, Full Gaali vs Sim Pure, bail, assists, Sahyadri Wall): Task 5 & Gates 2/5/6
   - `§7.2 / §9.1 / §9.4` (POD `FSimState ≤ 320 B`, `FRollbackBuffer<128>`, p99 ≤ 150 µs): Tasks 1, 5 & Gates 7/8
2. **Placeholders:** Zero `TODO`/`TBD`/elided code blocks.
3. **Type Consistency:** Verified `FSimState`, `FSimInput`, `FSimConfig`, `FGroundHit`, `ITerrainQuery`, `BikeSimulator::Step`, `FRollbackBuffer`, `StepRiderBody`, `SolveSuspensionEnd`, `SolveTyreForces`, and `StepDrivetrain` signatures match across all 6 tasks.
