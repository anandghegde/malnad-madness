# Malnad Madness

An open-world freestyle motocross stunt game set in the misty hill country (Malenadu) of Karnataka, built for Windows (DX12) and macOS (Apple Silicon / Metal).

- 📄 [Product Requirements Document](docs/PRD.md)
- ⚙️ [Physics Specification (`MMBikeSim`)](docs/PHYSICS_SPEC.md)
- 🗺️ [Phase 0 Core Plan](docs/plans/2026-11-27-mmbikesim-core.md)

## Status

**Phase 0 (Pre-production / Physics Prototype)** — in progress:
- ✅ Engine-agnostic 240 Hz C++20 `MMBikeSimCore` (`Suspension`, `TyreModel`, `Drivetrain`, `RiderBody`, `BikeSimulator`, `FRollbackBuffer<128>`) passing all 8 Phase 0 verification gates & `p99 ≤ 0.15 ms / bike / step` budget
- ✅ Lock-free cached terrain proxy (`FHeightfieldPatch`, 10 cm deformable `FRutGrid`, compact `FLocalStuntBVH`, and `FSahyadriPerimeter`)
- ✅ Stunt, combo, diminishing-returns, Kannada callout, landing grading, and **Full Gaali!** Flow State engine (`StuntSystem`)
- ✅ Session Markers, 6-character shareable Line Codes, 30 Hz ghost tracks, 15 s single-player Rewind buffer, and data-driven garage upgrade baker (`SessionTools`)
- ✅ Cross-platform Windows x64 + macOS ARM64 GitHub Actions CI
- ✅ UE5 project & plugin bridge scaffolded (`MalnadMadness.uproject`, `MMBikeSim.uplugin`, `MMBikeSimUE` movement/cache/data-assets/debug HUD, `AMMBikePawn`, `AMMGreyboxGameMode` 2P split-screen + tether)
- ⏳ UE5 Editor compile & greybox map authoring (install UE 5.5+ via Epic Games Launcher)

## Build & Test (`MMBikeSimCore`)

Requires CMake ≥ 3.22, a C++20 compiler (`clang++` or MSVC), and Ninja (or Visual Studio):

```bash
cmake -S Plugins/MMBikeSim -B Plugins/MMBikeSim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build Plugins/MMBikeSim/build
ctest --test-dir Plugins/MMBikeSim/build --output-on-failure -V
```

## Project structure

```
.github/workflows/  Cross-platform Win/Mac CI for MMBikeSimCore
docs/               Design docs (PRD, physics spec, implementation plans)
Plugins/MMBikeSim/  Custom 240 Hz bike + rider physics (engine-agnostic C++20 core + tests)
Source/             UE5 game module(s) (upcoming)
Content/            Unreal assets (Git LFS, upcoming)
```
