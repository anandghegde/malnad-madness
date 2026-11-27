# `MMBikeSim` — Bike & Rider Physics Technical Specification

| | |
|---|---|
| **Module** | `Plugins/MMBikeSim` (`MMBikeSimCore` + `MMBikeSimUE`) |
| **Parent PRD** | [docs/PRD.md](PRD.md) (Draft v0.2) |
| **Sim Rate** | Fixed **240 Hz** (`dt = 4.1667 ms`), render-rate independent (`PHY-01`) |
| **CPU Budget** | **≤ 0.15 ms / bike / step** on min-spec CPU (`§9.4`) |
| **Status** | Draft v0.1 — 2026-11-27 |

---

## 1. Purpose & Design Philosophy

`MMBikeSim` is the custom C++20 dirt-bike and rider simulation powering **Malnad Madness**. Its mandate is to match the weight, traction readability, and rider-body authority of top-tier motocross games (*MX vs ATV Legends*, *Riders Republic*) while remaining:

1. **Engine-agnostic at its core:** `MMBikeSimCore` has zero Unreal Engine / `UObject` / Chaos dependencies. It compiles as a standalone C++20 static library on Windows x64 and macOS ARM64 for unit tests, headless CI regression sweeps, and future dedicated servers.
2. **Rollback-native:** All dynamic state lives in a single trivially copyable POD struct (`FSimState`, ≤ 320 bytes), allowing 20–30 tick client-side prediction rollbacks in under ~2 ms with zero heap allocations.
3. **Arcade-accessible without a fake physics mode:** Assists modulate inputs and add bounded stabilizing torques on top of the exact same physical simulation — graduating from **Arcade** to **Pro** builds real muscle memory.
4. **Data-driven (`PHY-15`):** Every bike, upgrade part, tyre compound, surface, trick modifier, and assist curve lives in hot-reloadable data tables; upgrades modify real physical parameters rather than hidden stat multipliers.

---

## 2. Key Architecture Decisions

Three foundational choices shape the entire simulation. Each is documented with its rejected alternative so we can revisit deliberately if Phase 0 playtests demand it.

### ADR-01: Coupled 6-DOF Chassis + 3-DOF Spring-Damper Rider Mass (over Full Articulated Multi-Body)

* **Decision:** Model the bike as a **6-DOF rigid body** (`pos, quat, vel, angVel`) coupled to a **3-DOF spring-damper rider mass** in the bike's local frame (with dynamic CoM shift, parallel-axis inertia updates, equal-and-opposite reaction impulses, and trick inertia/grip modifiers). Detach into a full UE5 Chaos ragdoll only on bail (`PHY-13`).
* **Why:** A true multi-body Featherstone constraint solver (6-DOF chassis + 6-DOF articulated rider + triple-clamp + swingarm, *MX Bikes*-style) fights FMX trick animations, produces high-frequency constraint jitter at extreme landings, bloats rollback state, and burns tuning time. A coupled spring-damper rider mass delivers genuine weight-transfer, pre-load seat-bounce, landing lag, and bail thresholds in ~320 bytes of state at ≤ 0.08 ms/step.

### ADR-02: Lean-Angle Controller with Camber Thrust & Slip Counter-Steer (over Pure Handlebar Torque-Steer)

* **Decision:** Left stick commands a speed-scaled target lean/turn rate; an inner PD controller generates roll stabilization, camber thrust, and slip-coupled front-wheel counter-steering.
* **Why:** Pure handlebar torque-steering (*GP Bikes* / *MX Bikes*) has a steep multi-hour onboarding cliff that conflicts with stunt-focused arcade accessibility and couch split-screen. Lean-target control with real tyre slip and camber thrust stays immediately playable in Arcade while preserving full berm-slashing, rear-wheel drifting, scrubs, and whips in Pro.

### ADR-03: Lock-Free Local Heightfield + BVH Proxy (over Direct Chaos Raycasts in the 240 Hz Loop)

* **Decision:** `MMBikeSimCore` queries terrain through an abstract `ITerrainQuery` interface backed by a per-frame **local cached heightfield tile + compact BVH** of nearby static/dynamic stunt geometry (ramps, roofs, bridges, *Savu Baavi* barrel, deployable kickers).
* **Why:** Calling into UE5 Chaos scene locks 240 times/sec × 4 local bikes (plus 25-tick network rollbacks) causes frame spikes and lock contention. A cache-resident local proxy keeps wheel contact queries to ~2–5 µs and makes headless regression tests trivial.

---

## 3. Units, Coordinate Frames & Determinism

| Property | `MMBikeSimCore` Convention | UE5 Boundary Conversion (`MMBikeSimUE`) |
|---|---|---|
| Length / Mass / Time | SI: `m`, `kg`, `s`, `rad`, `N`, `N·m` | `1.0 m ↔ 100.0 cm` |
| Coordinate system | Right-handed, Z-up (`+X` fwd, `+Y` left, `+Z` up) | Mirror `Y` (`y_ue = -y_sim`), adjust roll/yaw quaternion handedness |
| Floating point | `float` (32-bit) in inner loop; `double` world-origin offset at UE LWC boundary | Build with `/fp:precise` (MSVC) and `-fno-fast-math` (Clang/Apple) |
| Timestep | Fixed `dt = 1.0f / 240.0f` s (`MAX_FRAME_DT = 0.05f`, max 12 substeps) | Render transforms interpolated by `alpha = accumulator / dt` |

**Cross-platform parity (`§8.3`):** Exact bit-for-bit lockstep determinism between Windows x64 and macOS ARM64 is *not* required (client-server reconciliation handles small drift). However, avoiding `-ffast-math` / FMA contraction differences (`#pragma fp_contract(off)`) keeps prediction divergence negligible over a 100 ms RTT window.

---

## 4. Module Layout & Core Loop

```
Plugins/MMBikeSim/
├── CMakeLists.txt                       # Standalone build (Win/Mac CI, no UE)
├── Source/
│   ├── MMBikeSimCore/                   # Pure C++20 static library
│   │   ├── Public/
│   │   │   ├── SimTypes.h               # Vec3, Quat, Mat3, FSimState, FSimInput
│   │   │   ├── SimConfig.h              # Bike, Tyre, Surface, Trick, Assist configs
│   │   │   ├── TerrainQuery.h           # ITerrainQuery + GroundHit + RutDelta
│   │   │   └── BikeSimulator.h          # Step(state, input, cfg, terrain, outEvents)
│   │   └── Private/
│   │       ├── Suspension.cpp
│   │       ├── TyreModel.cpp
│   │       ├── Drivetrain.cpp
│   │       ├── RiderBody.cpp
│   │       ├── AirAndTricks.cpp
│   │       ├── Assists.cpp
│   │       └── CrashAndLanding.cpp
│   ├── MMBikeSimTests/                  # Headless zero-dependency CTest regression & perf suite
│   └── MMBikeSimUE/                     # Thin UE5 plugin bridge
│       ├── MMBikeMovementComponent.*    # Fixed accumulator, visual smoothing, rollback
│       ├── MMTerrainProxyCache.*        # Per-frame local heightfield + BVH builder
│       ├── MMBikeDataAssets.*           # UDataAsset wrappers → POD SimConfig baker
│       └── MMBikeDebugOverlay.*         # Live tuning panel & force/slip visualizer
```

### 4.1 Per-Substep Execution Order (240 Hz)

Every call to `BikeSimulator::Step(FSimState& State, const FSimInput& RawInput, const FSimConfig& Cfg, const ITerrainQuery& Terrain, FSimStepEvents& OutEvents)` executes strictly in this order with **zero heap allocations**:

1. **Input & Assist Pre-Processing:** Apply control-preset mapping (Arcade vs. Pro), deadzones, one-stick rider derivation (if Arcade), auto-clutch, and traction-control slip cap.
2. **Rider Body & Trick Update:** Advance trick timer/phase, compute active CoM offset $\mathbf{p}_r$, trick inertia scale $\mathbf{s}_{\text{trick}}$, grip mask, rider spring-damper reaction force $\mathbf{F}_r$ (including pre-load crouch/pop), and update effective combined mass/CoM/inertia tensor $\mathbf{I}_{\text{eff}}$.
3. **Wheel & Suspension Queries:** Probe front and rear wheel arcs against `ITerrainQuery` (including `RutGrid` height delta), compute compression $s$, compression velocity $\dot{s}$, rising-rate spring + hydraulic bump-stop + asymmetric compression/rebound damping, and surface contact normal $\hat{\mathbf{n}}$.
4. **Drivetrain & Brakes:** Step engine RPM from torque curve, wet-clutch slip torque, gearbox ratios, shift cut, front brake, rear brake / stunt hand-brake, and wheel angular accelerations $\dot{\omega}_f, \dot{\omega}_r$.
5. **Tyre Forces (Ground Contact):** Update slip relaxation filters, evaluate Pacejka longitudinal/lateral/camber forces with friction ellipse and load sensitivity, rolling resistance, mud sinkage drag, and optional rut-centering lateral bias.
6. **Steering, Ground Stabilization & Air Control:**
   * *Grounded (≥ 1 wheel):* Apply lean-angle PD torque, counter-steer visual/physical wheel angle, and wheelie/stoppie pitch balance band.
   * *Airborne (0 wheels):* Apply rider pitch/yaw/roll control torques scaled by $\mathbf{I}_{\text{eff}}^{-1}$ plus wheel gyroscopic pitch reaction from throttle/rear-brake delta-$\omega$.
7. **Aerodynamics & Special Volumes:** Apply quadratic drag, frontal downforce/lift, and map-edge **Sahyadri Wall** impulse volume check (`WLD-11`).
8. **Symplectic Euler Integration:** Update linear velocity $\mathbf{v}$, angular velocity $\boldsymbol{\omega}$ (with gyroscopic $\boldsymbol{\omega} \times (\mathbf{I}_{\text{eff}}\boldsymbol{\omega})$ term), position $\mathbf{p}$, and orientation quaternion $\mathbf{q}$ (renormalized).
9. **Landing Grading & Crash Detection:** Evaluate touchdown impact impulse, wheel-to-slope alignment, suspension overload, rider separation distance, and trick grip mask → emit `FSimStepEvents` (`LandedPerfect`, `LandedGood`, `LandedSketchy`, `Bailed`, `PreloadPopped`, `ScrubDetected`, `WallRideTick`).

---

## 5. Mathematical Model

### 5.1 Coupled Bike + Rider Dynamics (`PHY-02`, `PHY-07`, `STN-01`)

Let bike mass be $m_b$, rider mass be $m_r$ (default `75 kg`), and total mass $M = m_b + m_r$.

The rider's CoM offset $\mathbf{p}_r \in \mathbb{R}^3$ (in bike local space, relative to neutral riding posture) tracks target $\mathbf{p}_{r,\text{target}}$ via a bounded spring-damper:

$$\mathbf{F}_r = \text{clamp}_{\|\cdot\| \le F_{r,\max}}\!\Big(k_r (\mathbf{p}_{r,\text{target}} - \mathbf{p}_r) - c_r \mathbf{v}_r\Big)$$

* **Target offset sources:**
  $$\mathbf{p}_{r,\text{target}} = \mathbf{p}_{\text{stick}} + \mathbf{p}_{\text{preload}} + \Delta\mathbf{p}_{\text{trick}}(\text{phase})$$
  * Right-stick bounds: $x \in [-0.30, +0.30]\text{ m}$, $y \in [-0.28, +0.28]\text{ m}$.
  * Pre-load crouch/extend: $z \in [-0.22, +0.18]\text{ m}$.
* **Chassis coupling:** The rider exerts equal-and-opposite reaction force $-\mathbf{F}_r$ and reaction torque $-\mathbf{p}_r \times \mathbf{F}_r$ onto the chassis. As the rider drops into a crouch and arrests their downward motion, $-\mathbf{F}_r$ loads the suspension downward; when they drive upward off the pegs near the lip, the initial downward push compresses the spring further before their upward momentum unweights and pulls the bike off the lip in phase with suspension rebound — producing genuine **pre-load / seat-bounce pop** (`PHY-07`).
* **Dynamic Inertia Tensor (Parallel Axis Theorem):**
  $$\mathbf{I}_{\text{eff}} = \mathbf{I}_b + \text{diag}(\mathbf{s}_{\text{trick}}) \cdot \mathbf{I}_{r,0} + m_r\!\left(\|\mathbf{p}_r\|^2 \mathbf{E}_3 - \mathbf{p}_r \otimes \mathbf{p}_r\right)$$
  * Active trick modifiers (`STN-01`) adjust $\mathbf{s}_{\text{trick}}$ smoothly over the trick's enter/hold/recover curve:
    * **Tucking (backflip/frontflip):** `s_trick.y = 0.76` → spins faster by conservation of angular momentum.
    * **Extending (Superman / Kiss of Death):** `s_trick.y = 1.28`, `p_r.x = -0.35 m`, `p_r.z = +0.28 m` → noticeably slows rotation and shifts nose balance.
    * **Grip mask (`uint8`):** `LeftHand | RightHand | LeftFoot | RightFoot | Seat`. Ground impact above `bailGripImpulse` while required grips are open forces a bail.

### 5.2 Suspension (`PHY-04`)

Each wheel (front fork tilted at rake angle $\alpha \approx 27^\circ$, rear swingarm approximated along rear shock travel axis) has travel $s \in [0, s_{\max}]$ (`s_max ≈ 0.30 m` front, `0.31 m` rear).

* **Multi-ray / Swept Wheel Probe:** Cast 5 short probes arranged across the lower wheel arc ($\pm 30^\circ$ fore/aft + tyre width) to prevent snagging on sharp step-ups, roots, or Mangalore roof tiles and to resolve smooth ramp-lip tangents.
* **Spring + Rising-Rate Linkage + Hydraulic Bump-Stop:**
  $$F_{\text{spring}}(s) = k \cdot (s + s_0) \cdot \left(1 + a_1 u + a_2 u^2\right) + F_{\text{bump}}(u), \qquad u = \frac{s}{s_{\max}}$$
  $$F_{\text{bump}}(u) = \begin{cases} 0 & u \le 0.85 \\ k_{\text{bump}} \left(\frac{u - 0.85}{0.15}\right)^3 & u > 0.85 \end{cases}$$
* **Two-Stage Asymmetric Damping:**
  $$F_{\text{damp}}(\dot{s}) = \begin{cases} c_{\text{comp,low}} \dot{s} & 0 \le \dot{s} \le \dot{s}_{\text{knee}} \\ c_{\text{comp,low}} \dot{s}_{\text{knee}} + c_{\text{comp,high}}(\dot{s} - \dot{s}_{\text{knee}}) & \dot{s} > \dot{s}_{\text{knee}} \\ c_{\text{reb}} \dot{s} & \dot{s} < 0 \end{cases}$$
* **Normal Force:** $F_z = \max(0, F_{\text{spring}} + F_{\text{damp}})$ applied along surface normal $\hat{\mathbf{n}}$ (projected from suspension axis).
* **Feel guarantee (`§4.2`):** On a 30 m gap landing ($v_z \approx -10\text{ to }-12\text{ m/s}$), the progressive bump-stop + high-speed compression absorbs ≥ 80% of vertical kinetic energy on the first stroke with rebound damping ratio $\zeta_{\text{reb}} \approx 0.95\text{–}1.15$, producing a planted, heavy thud with zero pogo rebound.
* **Garage Clicker Mapping (`§7.3`):** 20 clicks of compression/rebound scale $c_{\text{comp}}, c_{\text{reb}}$ across `0.70×` to `1.35×`. **Freestyle High-Rebound Valving** lowers rebound damping in the upper 50% of travel to boost pre-load pop while preserving heavy bottom-out damping on deep landings.

### 5.3 Tyre Model, Camber Thrust & Surfaces (`PHY-05`, `PHY-10`, `PHY-12`)

For each grounded wheel with contact patch velocity $(v_{\text{long}}, v_{\text{lat}})$ on the ground tangent plane, wheel angular speed $\omega$, effective radius $r_w$, and camber angle $\gamma$ relative to $\hat{\mathbf{n}}$:

* **Regularized Slip & Relaxation Length:**
  $$\kappa_{\text{raw}} = \frac{\omega r_w - v_{\text{long}}}{\max(|v_{\text{long}}|, |\omega r_w|, 0.5)}, \qquad \alpha_{\text{raw}} = \text{atan2}\!\left(-v_{\text{lat}}, \max(|v_{\text{long}}|, 0.5)\right)$$
  Relaxation filter ($\sigma_x \approx 0.16\text{ m}, \sigma_y \approx 0.22\text{ m}$):
  $$\dot{\kappa} = \frac{\max(|v_{\text{long}}|, 1.0)}{\sigma_x}(\kappa_{\text{raw}} - \kappa), \qquad \dot{\alpha} = \frac{\max(|v_{\text{long}}|, 1.0)}{\sigma_y}(\alpha_{\text{raw}} - \alpha)$$
* **Load Sensitivity:**
  $$F_{z,\text{eff}} = F_z \cdot \text{clamp}\!\left(1 - \lambda_z \frac{F_z}{F_{z,\text{ref}}},\ 0.65,\ 1.10\right)$$
* **Simplified Pacejka + Camber Thrust:**
  $$F_{x0} = \mu_x F_{z,\text{eff}} \sin\!\Big(C_x \arctan\!\big(B_x \kappa - E_x(B_x \kappa - \arctan(B_x \kappa))\big)\Big)$$
  $$F_{y0} = \mu_y F_{z,\text{eff}} \sin\!\Big(C_y \arctan\!\big(B_y \alpha - E_y(B_y \alpha - \arctan(B_y \alpha))\big)\Big) + C_\gamma \mu_y F_{z,\text{eff}} \sin\gamma$$
* **Combined-Slip Friction Ellipse:** Scale $(F_{x0}, F_{y0})$ smoothly when $\left(\frac{F_{x0}}{\mu_x F_{z,\text{eff}}}\right)^2 + \left(\frac{F_{y0}}{\mu_y F_{z,\text{eff}}}\right)^2 > 1$ so snapping the throttle mid-corner breaks rear lateral traction smoothly into a controllable drift.
* **Wall-Ride & *Savu Baavi* Well of Death (`PHY-09`, `§6.1`):** Because $F_z$ is computed purely from suspension compression along surface normal $\hat{\mathbf{n}}$ (never assuming flat gravity $mg$), centrifugal acceleration $v^2/R$ inside the vertical wooden Well-of-Death barrel or curved Sakleshpur tunnels naturally generates sufficient normal force to hold the bike on vertical surfaces whenever speed exceeds $v_{\min} = \sqrt{g R / \mu_y}$ (e.g., ~30 km/h inside a 6 m radius barrel on dry wood!).

#### Baseline Surface Material Table (`PHY-10`, `PHY-12`)

Wetness $w \in [0, 1]$ (driven by weather / *Mungaru* monsoon) interpolates friction and drag between dry and saturated values.

| Surface | Dry $\mu_x$ | Dry $\mu_y$ | Wet $\mu$ Scale | Rolling Drag | Sinkage (m) | Rut Rate | Notes |
|---|---|---|---|---|---|---|---|
| `DryLaterite` | 0.92 | 0.88 | 0.62 | 0.030 | 0.01 | 0.25 | Signature Malnad red clay — crisp roost |
| `WetLaterite` | 0.60 | 0.56 | 0.85 | 0.055 | 0.04 | 0.85 | Slick red slush during monsoon |
| `Loam` | 1.05 | 1.00 | 0.82 | 0.045 | 0.05 | 1.00 | Ideal prime MX traction & deep ruts |
| `Sand` | 0.78 | 0.72 | 1.05 | 0.085 | 0.07 | 0.95 | High drag; rewards rear weight shift |
| `MudDeep` | 0.48 | 0.42 | 0.78 | 0.130 | 0.11 | 1.00 | Kambala strip & flooded paddies |
| `Gravel` | 0.75 | 0.68 | 0.88 | 0.040 | 0.02 | 0.30 | Loose drift surface on estate tracks |
| `RockDry` | 1.02 | 0.98 | 0.45 | 0.018 | 0.00 | 0.00 | Wet mossy rock becomes treacherous |
| `Grass` | 0.80 | 0.76 | 0.65 | 0.035 | 0.01 | 0.20 | Kodachadri ridge meadows |
| `Tarmac` | 1.18 | 1.15 | 0.78 | 0.014 | 0.00 | 0.00 | Ghat Highway; fastest roll-in speeds |
| `Wood` | 0.88 | 0.85 | 0.58 | 0.020 | 0.00 | 0.00 | Rope bridges, kickers & *Savu Baavi* |
| `ShallowWater` | 0.62 | 0.58 | 1.00 | 0.095 | 0.03 | 0.00 | Splash drag + washes bike mud (`GFX-05`) |
| `FloodedSpillway` | 0.52 | 0.46 | 1.00 | 0.015 | 0.00 | 0.00 | Active *Mungaru* hydroplane launch chutes |
| `MangaloreTile` | 0.82 | 0.75 | 0.60 | 0.024 | 0.00 | 0.00 | Estate rooftops; triggers loose-tile props |

Tyre compounds (**Hard-Pack**, **Intermediate**, **Soft/Mud-Paddle**, **Street/Stunt**) apply per-surface $(\mu, \text{drag})$ multipliers from `FTyreCompoundConfig`.

### 5.4 Drivetrain, Clutch & Brakes (`PHY-06`)

* **Engine:** 16-point torque lookup $\tau_{\text{eng}}(\text{RPM})$ interpolated linearly and scaled by throttle opening; rev limiter cuts spark cleanly above $\text{RPM}_{\max}$ with realistic bounce. Engine braking torque $\tau_{\text{eb}}(\text{RPM})$ acts when throttle < 0.05 (low on 2-strokes, strong on 4-strokes).
* **Wet Clutch:** Smooth slip torque bounded by engagement $u_{\text{cl}} \in [0, 1]$:
  $$\tau_{\text{cl}} = \text{clamp}\!\big(k_{\text{cl}}(\omega_{\text{eng}} - \omega_{\text{gb}}),\ -u_{\text{cl}}\tau_{\text{cl},\max},\ +u_{\text{cl}}\tau_{\text{cl},\max}\big)$$
  Clutch-popping (briefly pulling `LB`, revving into powerband, releasing) delivers a clean torque spike for wheelies, steep hill starts, and short-runup gaps.
* **Gearbox:** 5- or 6-speed gear ratios × primary × final drive (tunable front/rear sprocket teeth in garage); 60 ms shift cut; auto-shift assist uses RPM thresholds + hysteresis timer so it never hunts on bumps.
* **Brakes:** Independent front brake (`LT`, peak ~750 N·m, enables nose-dive stoppies) and rear brake / stunt hand-brake (`B`, peak ~550 N·m, enables wheelie modulation, slide-entry into berms, and mid-air brake-taps).

### 5.5 Ground Lean, Air Control & Advanced Techniques (`PHY-03`, `PHY-08`, `PHY-09`)

* **Ground Lean & Steering:**
  * Target roll angle $\phi_{\text{target}} = \text{LeftStick}_x \cdot \phi_{\max}(v) + \Delta\phi_{\text{rider}}(\mathbf{p}_{r,y})$ (up to ~54° at speed, narrower at low speed to keep slow technical rock crawling readable).
  * Roll torque: $\tau_x = K_p(\phi_{\text{target}} - \phi) - K_d \dot{\phi}$, smoothly faded to zero when airborne.
  * Front wheel steer angle blends geometry-driven turn-in with rear-slip counter-steering ($\delta = \delta_{\text{turn}} - k_{\text{cs}} \alpha_{\text{rear}}$) for visual authenticity and controlled dirt drifts.
* **In-Air Control & Wheel Gyroscopic Pitch (`PHY-08`):**
  * Left stick commands roll/yaw torques; right stick commands pitch/whip throw; all angular accelerations scale inversely with $\mathbf{I}_{\text{eff}}$ (so lighter subframes and tucked trick poses rotate noticeably faster).
  * **Wheel Gyroscopic Reaction:** Rear-wheel angular impulse $\Delta L_w = I_{w,\text{rear}} \Delta\omega_r$ transfers an equal-and-opposite pitch impulse $-\Delta L_w$ directly to the chassis:
    * Pinning throttle mid-air (*panic rev*) lifts the front wheel.
    * Tapping rear brake (`B`) mid-air halts wheel spin and pitches the nose down cleanly onto steep landings.
* **Emergent Techniques (`PHY-09`):**
  * **Pre-load Pop (`PHY-07`):** Crouching during the final `0.35 s` on a ramp face compresses suspension; releasing within `±0.10 s` of rear-wheel liftoff applies a timing-graded upward boost (+12–24% peak height depending on timing quality and Freestyle shock valving).
  * **Scrub:** Approaching a lip leaned past `32°` with counter-rider shift redirects part of the vertical ramp impulse laterally and lowers peak trajectory by ~15–25% for faster racing airtime.
  * **Whip:** Opposing left/right stick inputs mid-air yaw and roll the bike sideways while counter-weighting the rider; straightening back within `±18°` yaw before touchdown earns Whip style bonus.
  * **Wheelie / Manual / Stoppie:** Governed by real pitch balance around the active wheel contact patch, enhanced with a narrow **balance-point damping sweet spot** (wider in Arcade, tighter in Pro) so air-to-ground manual combo chains feel deeply skill-rewarding.

### 5.6 Landing Grading & Crash Detection (`PHY-13`, `STN-04`)

On transition from `Airborne` (air time > 0.25 s) to `Grounded`:

| Grade | Conditions | Physics & Scoring Outcome |
|---|---|---|
| **Perfect** | Both wheels touch within `0.14 s`, chassis pitch within `±12°` of slope, yaw alignment `≤ 14°`, roll within `±18°`, all required grips closed | Smooth damped landing, full combo multiplier + Perfect bonus + Gaali meter boost |
| **Good** | Pitch within `±24°`, yaw `≤ 26°`, roll `≤ 30°`, grips closed, peak normal impulse below overload | Normal damped landing, combo continues |
| **Sketchy Save** | Near threshold (pitch `24°–36°`, yaw `26°–40°`, near-bottom-out spike, or last-frame grip recovery) | Rider visually compresses/stumbles (`p_r` spike), heavy suspension thud, **"Sketchy Save!"** risk bonus if rider stays on for `0.6 s` |
| **Bail / Crash** | Exceeds landing angles, vertical impulse exceeds rider separation limit, chassis/head collider hits world, or touches down with required trick grips open | `bBailed = true`; detach rider to UE5 Chaos ragdoll with exact world velocity; reset combo; allow instant reset (`Y`) or auto-recover in < 2.0 s |

**Full Gaali! Flow State (`STN-08`):** When `FullGaaliActive == true` and `SimPureMode == false`, trick recovery speed increases by `1.15×` and the Perfect/Good landing window widens by `+3°`. In `SimPureMode == true`, physics tolerances remain completely untouched (score & percussion audio only).

---

## 6. Baseline Bike Class Parameters (`PHY-16`, `§7.3`)

Concrete Day-1 tuning starting points (before upgrades):

| Parameter | Retro 2T Scrambler *(Starter)* | 125cc 2T | 250cc 2T | 250F | 450F | Freestyle-Spec |
|---|---|---|---|---|---|---|
| Dry bike mass $m_b$ (kg) | 122 | 94 | 103 | 105 | 112 | 98 |
| Peak power (kW / hp) | 16 / 21 | 28 / 38 | 38 / 51 | 33 / 44 | 45 / 60 | 39 / 52 |
| Peak torque (N·m @ RPM) | 22 @ 6500 | 26 @ 10500 | 44 @ 8000 | 30 @ 9500 | 51 @ 7500 | 45 @ 8000 |
| Redline (RPM) | 9,500 | 12,800 | 10,500 | 13,800 | 11,500 | 10,800 |
| Engine braking scale | 0.25 | 0.20 | 0.25 | 0.85 | 1.00 | 0.30 |
| Front / Rear travel (m) | 0.20 / 0.19 | 0.30 / 0.31 | 0.30 / 0.31 | 0.30 / 0.31 | 0.30 / 0.31 | 0.31 / 0.32 |
| Pitch inertia $I_{yy}$ ($\text{kg}\cdot\text{m}^2$) | 46 | 35 | 39 | 41 | 45 | 34 |
| Wheelbase (m) | 1.38 | 1.46 | 1.48 | 1.48 | 1.49 | 1.46 |
| Trick recovery multiplier | 0.90× | 1.12× | 1.05× | 1.00× | 0.94× | **1.25×** |

### Upgrade Physics Modifiers (`§7.3`)

Every garage part maps directly to parameter deltas in `FBikePhysicsConfig`:
* **Engine / Exhaust / Intake / ECU:** Reshapes the 16-point torque curve, shifts powerband RPM, alters flywheel inertia and MetaSounds exhaust profile.
* **FMX Seat Cutouts / Grab Holes & Flip Levers:** Increases trick transition/recovery speed (+10–18%) and widens mid-air grab-release tolerance.
* **Lightweight Titanium Subframe & Swingarm:** `-5 kg` mass, `-10%` $(I_{xx}, I_{yy}, I_{zz})$ → snappier flips & whips, slightly lower high-speed straight-line roll damping (`-8%`).
* **Freestyle High-Rebound Shock Valving:** `+12%` pre-load launch efficiency while preserving deep-stroke bottom-out protection.
* **Stunt Rear Hand-Brake + Oversized Front Rotor:** `+20%` brake modulation resolution and wider wheelie/stoppie pitch-control authority.

---

## 7. Terrain Proxy, Deformable Ruts & Rollback State (`§8.3`, `§9.1`, `§9.4`)

### 7.1 `ITerrainQuery` & Per-Frame Local Cache

```cpp
struct FGroundHit {
    Vec3    Position;
    Vec3    Normal;
    Vec3    SurfaceVelocity;   // Non-zero on moving buses, lorries, swaying bridges
    uint8_t SurfaceId;         // Index into FSurfaceConfig table
    float   Wetness;           // 0..1 (rain / Mungaru)
    float   RutDepth;          // Meters from RutGrid
    float   RutSlopeLateral;   // Gentle wheel-centering bias inside deep ruts
    bool    bHit;
};

class ITerrainQuery {
public:
    virtual ~ITerrainQuery() = default;
    virtual FGroundHit ProbeWheelRay(const Vec3& Start, const Vec3& End, float TyreRadius) const = 0;
};
```

* **`MMTerrainProxyCache` (UE5 side):** Once per render frame (60 Hz), extracts a **24 m × 24 m heightfield patch** around each simulated bike (including current `RutGrid` offsets) plus a compact **local BVH of ≤ 256 triangles/capsules** for nearby static/dynamic stunt meshes (ramps, Mangalore rooftops, rope bridges, *Savu Baavi* wooden barrel, deployable kickers, moving Ghat buses).
* **Moving surfaces (`WLD-06`, `WLD-07`):** `SurfaceVelocity` carries linear velocity from swaying rope bridges and moving Ghat buses/lorries directly into tyre slip kinematics — allowing clean touches and springboard launches off moving geometry.
* **Deformable ruts (`PHY-11`, `GFX-03`):** Grounded wheels on deformable surfaces (`RutRate > 0`) write depth increments (`0` to `0.18 m`) into an active 10 cm texel `RutGrid` around high-traffic trails/tracks, synced lazily to UE5's Runtime Virtual Texture displacement buffer and quantized deltas over the network.

### 7.2 Rollback POD State & Memory Budget

```cpp
struct alignas(16) FWheelState {
    float Compression;       // 0..s_max
    float CompressionVel;    // m/s
    float SpinRate;          // rad/s
    float SlipLongFiltered;  // Relaxation-filtered kappa
    float SlipLatFiltered;   // Relaxation-filtered alpha
    float SteerAngle;        // rad (front only)
    uint8_t LastSurfaceId;
    uint8_t bGrounded;
    uint16_t Pad;
};

struct alignas(16) FSimState {
    uint32_t Tick;
    Vec3     Position;
    Quat     Orientation;
    Vec3     LinearVel;
    Vec3     AngularVel;
    Vec3     RiderOffset;       // Local bike space
    Vec3     RiderVel;
    FWheelState FrontWheel;
    FWheelState RearWheel;
    float    EngineRPM;
    float    ClutchSlip;
    float    ShiftTimer;
    float    AirTime;
    float    PreloadCharge;
    float    TrickPhase;        // 0..1
    uint16_t ActiveTrickId;
    uint8_t  CurrentGear;
    uint8_t  GripMask;          // Hands / Feet / Seat bitflags
    uint8_t  Flags;             // bBailed, bFullGaali, bScrubbing, bWallRiding
    uint8_t  Pad[3];
};
static_assert(std::is_trivially_copyable_v<FSimState>);
static_assert(sizeof(FSimState) <= 320);
```

* **Rollback ring buffer:** 128 ticks (~0.53 s at 240 Hz) = **~40 KB per bike**.
* **Visual smoothing:** When server reconciliation updates `FSimState` and replays buffered inputs, any residual position/rotation error $(\Delta\mathbf{p}, \Delta\mathbf{q})$ is absorbed into a render-only smoothing offset decayed exponentially ($\tau \approx 0.08\text{ s}$) so small corrections are invisible (errors > 2.5 m snap cleanly).
* **Single-player Rewind (`PHY-14`):** Captures `FSimState` snapshots at 30 Hz into a 15-second ring buffer (~144 KB) — zero extra simulation code required.

### 7.3 CPU Performance Budget (`§9.4`)

Target on Windows Min (6-core desktop) & Mac Min (M1):

| Sub-stage | Budget (µs / bike / step) |
|---|---|
| Input, assists, rider & trick inertia | 12 µs |
| Multi-ray wheel queries (front + rear, cached proxy) | 35 µs |
| Suspension + Pacejka tyre + drivetrain | 28 µs |
| Stabilization / air gyro / integration / landing | 15 µs |
| **Total per bike (target / hard cap)** | **~90 µs target / 150 µs hard cap** |

At `≤ 150 µs` per step:
* 4 local split-screen bikes = `≤ 0.60 ms` per sim step (`≤ 2.4 ms` per 60 fps frame).
* 25-tick online rollback replay for 1 local bike = `≤ 2.25 ms` typical (single-frame worst case well under 16.6 ms).

---

## 8. Assists & Presets (`PHY-14`, `§10`)

Every assist is an independently toggleable curve/flag inside `FAssistConfig`:

| Assist | Arcade Preset | Pro Preset | Implementation Inside `MMBikeSimCore` |
|---|---|---|---|
| One-Stick Rider Weight | On | Off | Derives `p_r` from left stick, accel/brake pitch, and upcoming terrain slope |
| Stability Assist | High (`0.8`) | Low (`0.1`) | Scales roll/yaw damping and low-speed upright assist below 4 m/s |
| Traction Control | On (`0.7`) | Off | Softly trims throttle when rear $\kappa > 1.15 \times \kappa_{\text{peak}}$ |
| Auto-Clutch & Auto-Shift | On | Off (opt-in) | Engages clutch smoothly below 35% RPM; shifts with 0.35 s hysteresis |
| Pre-load Input | Single button (`X`) | Right-stick rhythm | Both feed identical `PreloadCharge` into `RiderBody.cpp` |
| Landing Assist | Medium (`0.6`) | Off | Gentle alignment torque during final 0.35 s before touchdown when no trick is held |
| Wheelie/Manual Balance Band | Wide (`±10°`) | Narrow (`±4°`) | Soft pitch damping inside balance angle window |

---

## 9. Verification, Telemetry & Phase 0 Exit Gates (`§4.2`, `§9.6`, `§15`)

### 9.1 Automated Headless Test Suite (`MMBikeSimTests`)

Runs on every commit in both Windows x64 and macOS ARM64 CI:

1. **Acceleration & Gear Curves:** Verify each bike class hits target 0–80 km/h and top-speed bounds on `Tarmac` and `DryLaterite`; verify 2-stroke powerband spike vs. 4-stroke linear pull.
2. **Heavy Landing & Bump-Stop Test (`§4.2`):** Drop bike at `22 m/s` from `h = 3.5 m` onto flat `DryLaterite` (normal impact speed `≈ 8.3 m/s`) and from `h = 6.5 m` onto a 10° downslope; assert bump-stop engages and suspension absorbs impact without rebound leaving ground (`bGrounded` stays true, peak rebound lift < 5 cm).
3. **Pre-load Pop Delta:** Compare identical ramp launch with and without timed pre-load; assert apex height gain is within `+15%` to `+25%`.
4. **Berm Drift & Traction Breakaway:** High-speed constant-radius turn on `DryLaterite` with increasing throttle; assert monotonic transition into rear slip with zero numerical NaNs or oscillation.
5. **Vertical *Savu Baavi* Wall-Ride:** Enter a 6 m radius vertical cylinder (`Wood`) at `35 km/h`; assert bike sustains horizontal loop for ≥ 3 revolutions with positive normal load $F_z > 0$, and exits cleanly over top rim.
6. **Trick Inertia & Grip Bail:** Assert backflip angular velocity increases ≥ 15% when tucked vs. neutral, and landing with `Hands` bit cleared triggers `Bailed`.
7. **Rollback Consistency:** Replay 25 ticks from saved `FSimState` with identical `FSimInput` stream; assert final position delta `< 1e-4 m` and quaternion dot `> 0.999999`.
8. **Microbenchmark Gate:** 10,000 steps × 4 bikes on CI runners; fail build if `p99` exceeds `0.15 ms / bike / step`.

### 9.2 In-Engine Dev Telemetry & Live Tuning (`PHY-15`)

Phase 0 includes an on-screen debug overlay (`MMBikeDebugOverlay`) toggling:
* Live suspension travel bars (compression/rebound velocity + bump-stop indicator).
* Tyre slip circle & friction-ellipse gauge (rear & front) — lets feel testers *see* traction breakaway.
* CoM & rider offset 3D gizmo + `I_eff` readout.
* Live slider hot-reload for every parameter in `FBikePhysicsConfig`, `FSurfaceConfig`, and `FAssistConfig`, with one-click export back to DataAssets.
