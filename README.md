# Malnad Madness

An open-world freestyle motocross stunt game set in the misty hill country (Malenadu) of Karnataka, built for Windows (DX12) and macOS (Apple Silicon / Metal).

- 📄 [Product Requirements Document](docs/PRD.md)
- ⚙️ [Physics Specification (`MMBikeSim`)](docs/PHYSICS_SPEC.md)

## Status

Pre-production. The PRD is in draft, and no code exists yet.

## Planned structure

```
docs/            Design docs (PRD, physics spec, netcode spec)
Source/          UE5 game module(s)
Plugins/MMBikeSim/  Custom bike + rider physics (engine-agnostic C++ core)
Content/         Unreal assets (Git LFS)
```
