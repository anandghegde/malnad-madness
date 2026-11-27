# Malnad Madness — Product Requirements Document

| | |
|---|---|
| **Product** | Malnad Madness (working title) |
| **Genre** | Open-world freestyle motocross / stunt riding |
| **Platforms** | Windows 10/11 (DX12), macOS 14+ on Apple Silicon (Metal) |
| **Modes** | Single-player career, free roam, split-screen (2–4P), online (up to 16P) |
| **Status** | Draft v0.1 — 2026-11-27 |

---

## 1. Vision

> *Rip through the misty Western Ghats — red laterite trails, coffee estates, monsoon mud and waterfall gaps — and turn every hill into a launch ramp.*

Malnad Madness is an open-world dirt-bike stunt game set in a stylised version of **Malenadu**, the hilly rainforest belt of Karnataka. Players free-ride a large, seamless map, chain tricks into huge combos for stunt points, enter events scattered across the world, and spend winnings to upgrade parts or buy new bikes.

The bar for feel is set by the best in the genre (MX vs ATV Legends, Riders Republic): weighty, readable, skill-rewarding physics where the rider's body is part of the simulation. The tone is fun-first and arcade-accessible on the surface, with a simulation underneath for players who want to master it.

### 1.1 Design pillars

1. **Feel is everything.** The bike and rider must feel physically right before any other feature matters. A player should be able to *feel* compression, traction loss, and weight transfer.
2. **The world is the playground.** Every slope, rock, log and rooftop is a potential line. Stunt opportunities emerge from terrain, not only from placed ramps.
3. **Style pays.** Scoring rewards creativity, flow and risk — not just repeating one high-value trick.
4. **Play together, instantly.** Couch split-screen and online free-roam are first-class, not bolt-ons.
5. **Rooted in Karnataka.** Landscape, architecture, music, language and humour are distinctly local and proud of it, while staying readable to a global audience.

### 1.2 Goals

- Ship a premium PC/Mac title with a bike-physics model competitive with AAA motocross games.
- One open map (~25–40 km²) at 1.0, with room for expansion regions.
- Couch co-op/versus (2P at launch, 4P target) and online play with Windows↔Mac crossplay.
- A progression loop that keeps players riding 30+ hours.

### 1.3 Non-goals (for 1.0)

- Consoles, mobile, or VR (architecture should not preclude consoles later).
- Licensed real-world bike brands or pro riders (fictional manufacturers instead — see §7.3).
- ATVs, trucks, bicycles or other vehicle classes (possible DLC).
- A narrative-heavy story mode.
- Esports-grade competitive ranked play.

---

## 2. Target audience

| Segment | Description | What they want |
|---|---|---|
| **Freestylers** | Fans of Motocross Madness, Trials, Riders Republic | Big air, tricks, creative lines, sharing clips |
| **Sim riders** | MX vs ATV / MXGP players | Deep physics, rider control, tuning |
| **Couch players** | Friends/siblings sharing one PC | Instant split-screen fun, silly crashes |
| **Indian / Kannadiga gamers** | Underserved by local-flavoured AAA content | Recognisable places, language, humour |

Age rating target: PEGI 12 / ESRB T (crashes with ragdoll, no gore).

---

## 3. Core gameplay loop

```
Ride the open world ──► discover lines, jumps, collectibles, events
        ▲                               │
        │                               ▼
Upgrade bike / buy new bike  ◄── win events, earn Kaasu + XP + parts
```

- **Moment-to-moment:** read terrain → preload → launch → trick → land clean → keep flow.
- **Session (20–40 min):** free-roam toward an event, win it, unlock the next tier, tinker in the garage.
- **Long-term:** progress through rider levels and event tiers, unlock regions, build a bike collection, master hard challenges.

---

## 4. Riding & physics (top priority)

### 4.1 Requirements

| ID | Requirement | Priority |
|---|---|---|
| PHY-01 | Custom bike simulation running at a fixed **240 Hz** substep, independent of render frame rate | P0 |
| PHY-02 | **Two-body model:** bike and rider are separate physical bodies linked by joints (hands, feet, seat). Rider weight shift changes bike dynamics. | P0 |
| PHY-03 | **Independent rider control:** left stick steers / leans the bike; right stick shifts rider weight forward/back/left/right (in the spirit of MX vs ATV's "Rhythm" control). An "assisted" scheme maps both to one stick. | P0 |
| PHY-04 | **Suspension:** front fork and rear shock with spring rate, preload, compression and rebound damping, progressive bottom-out. Visible compression on the model. | P0 |
| PHY-05 | **Tyre model:** slip-based (simplified Pacejka / brush model) with longitudinal and lateral slip, per-surface friction curves, and load sensitivity | P0 |
| PHY-06 | **Drivetrain:** engine torque curve, gearbox (manual + auto), clutch with slip (for clutch-pops, wheelies, scrubs), engine braking, rev limiter | P0 |
| PHY-07 | **Pre-load / pop:** compressing the suspension before a lip and releasing gives extra height. Timing-based skill. | P0 |
| PHY-08 | **In-air control:** rider input rotates the bike (pitch/yaw/roll) with realistic inertia; throttle/brake in air changes pitch via wheel gyroscopic effect | P0 |
| PHY-09 | **Advanced techniques:** scrubbing, whips, seat bounces, wall rides, stoppies, wheelies, manuals, nose-pivots, berm slashing | P1 |
| PHY-10 | **Surfaces:** at least 10 surface types — laterite (dry/wet), loam, sand, mud, gravel, rock, grass, tarmac, wood, shallow water — each with its own friction, rolling resistance, roost particles and sound | P0 |
| PHY-11 | **Deformable terrain:** dynamic ruts and tyre tracks in mud/loam/sand, persistent per session, synced in multiplayer (cosmetic + light physical effect) | P1 |
| PHY-12 | **Weather effects on physics:** rain makes surfaces wet over time; puddles; mud depth affects traction | P1 |
| PHY-13 | **Crashes:** physics-driven crash detection (impact impulse, rider separation threshold, bad landing angle). Full ragdoll with blend-back to the bike. Quick reset (< 2 s) and a manual reset button. | P0 |
| PHY-14 | **Assists (toggleable):** landing assist, traction control, auto-clutch, stability assist, rewind (single-player only) | P0 |
| PHY-15 | **Tunable data:** every physics parameter lives in data assets so designers can tune without code changes; a live tuning panel in dev builds | P0 |
| PHY-16 | **Bike classes:** 125cc 2-stroke, 250cc 2-stroke, 250F, 450F, plus a freestyle-specific bike with grab handles. Each feels distinctly different. | P1 |

### 4.2 Feel targets

- Throttle-to-motion latency < 50 ms at 60 fps (input sampled at sim rate).
- Landing a 30 m gap should feel like a heavy, damped impact, not a bounce.
- A skilled player can feel and hear rear traction break loose before it happens.
- Blind playtest benchmark: in A/B tests against reference footage of MX vs ATV Legends, at least 70% of testers rate the feel "as good or better".

### 4.3 Camera

Chase camera with velocity-based FOV and look-ahead, a helmet cam, a cinematic trick cam (optional slow-mo on big airs), and a free photo mode. The camera must never clip through terrain and must stay readable when the bike is upside down.

---

## 5. Stunts & scoring

### 5.1 Trick system

- **Trick inputs:** a modifier (bumper/shift) plus a direction on the right stick or a face button triggers tricks. Hold the input to extend the trick; release it in time to recover. Tricks are animation-driven on the rider, with physics consequences (centre-of-mass shift).
- **Trick list for 1.0 (~40 tricks)** across categories:
  - *Grabs:* seat grab, can-can, nac-nac, heel clicker, Superman, Superman seat grab, Indian air, cliffhanger, rock solid, Kiss of Death, lazy boy, Hart attack
  - *Rotations:* backflip, front flip, 360, flat spin, Cordova, double backflip (unlock), 540 (unlock)
  - *Style:* whip, table top, scrub, one-hander, no-hander, no-footer
  - *Ground:* wheelie, stoppie, manual, nose pivot, burnout, donut
  - *Environmental:* wall ride, roof gap, bridge gap, waterfall drop, tree tap
- **Combo system:** tricks chain within one air time, and air-to-ground combos continue through manuals/wheelies. A combo multiplier grows with variety and resets on a crash or a bail.
- **Diminishing returns:** repeating the same trick in a combo or session gives less score, which rewards variety.
- **Risk:** bonuses for near-misses, landing close to a crash threshold ("sketchy save"), and holding a trick late.

### 5.2 Score presentation — Kannada callouts

On-screen and voiced hype callouts scale with combo size, using Bangalore slang:

| Combo tier | Callout |
|---|---|
| Small | **"Chennagide!"** (nice) |
| Medium | **"Bombaat!"** (fantastic) |
| Big | **"Sakkath!"** (superb) |
| Huge | **"Dhool!"** (killer) |
| Legendary | **"MALNAD MADNESS!"** |

A **Gaali meter** shows air time, and **"Full Gaali!"** fires when you max it out. Callouts can be switched between Kannada, English or a mix.

### 5.3 Requirements

| ID | Requirement | Priority |
|---|---|---|
| STN-01 | Trick input system with hold/extend/release | P0 |
| STN-02 | ≥ 25 tricks at the vertical slice, ≥ 40 at 1.0 | P0 |
| STN-03 | Combo, multiplier, variety and bail logic | P0 |
| STN-04 | Landing quality grading (perfect / good / sketchy / bail) based on wheel alignment and suspension load | P0 |
| STN-05 | Scoring rules in data tables (designer-tunable) | P0 |
| STN-06 | Trick-unlock progression (advanced tricks unlocked by rider level) | P1 |
| STN-07 | Replay system: last 60 s saved automatically, with export to MP4 for sharing | P1 |

---

## 6. Open world — "Malenadu"

### 6.1 Map

A single seamless map (target 25–40 km² at 1.0), streamed with no loading screens. It's a stylised but recognisable take on the Western Ghats.

| Zone | Character | Stunt features |
|---|---|---|
| **Kodachadri Ridge** | High grassy ridges, mist, cliff edges | Huge natural gaps, downhill speed lines |
| **Coffee Estates (Chikmagalur-style)** | Terraced slopes, estate bungalows, shade trees | Terrace drops, rooftop gaps, tight tech trails |
| **Areca & Paddy Valley** | Flooded paddies, bunds, villages | Mud riding, bund jumps, splash zones |
| **Jog-style Falls Gorge** | Giant waterfall, gorge, rope bridges | Waterfall gaps, cliff drops, wall rides |
| **Laterite Quarry** | Red stone pits, conveyors, cranes | Freestyle park built from quarry gear |
| **Temple Town** | Hoysala-style stone architecture, chariot street, fair grounds | Street stunts, fair-ground ramps (respectful — see §13) |
| **Ghat Highway** | Hairpin bends, tunnels, lorries | Speed runs, road gaps |
| **Garadi HQ** | Hub: garage, rider lounge, event board, practice MX track | Tutorials, custom track editor (post-1.0) |

**Expansion regions** (post-1.0): Hampi boulder lands, the Coorg/Kodagu monsoon forest, and the Karwar coast (beach and dunes).

### 6.2 World features

| ID | Requirement | Priority |
|---|---|---|
| WLD-01 | Seamless streaming open world with fast travel between discovered points | P0 |
| WLD-02 | Dynamic time of day | P0 |
| WLD-03 | Weather: clear, overcast, mist, monsoon rain. Rain affects surfaces (PHY-12). | P1 |
| WLD-04 | Discoverable stunt spots ("Gaali Points") that score a one-off bonus for landing a marked gap or line | P0 |
| WLD-05 | Collectibles: hidden stickers, lost helmets, Kannada slang cards (a fun glossary) | P2 |
| WLD-06 | Ambient life: cattle, birds, village traffic and other riders. Light and non-blocking, ideally cleared out of events. | P2 |
| WLD-07 | Destructible props (fences, crates, haystacks, banana-leaf stalls) with physics | P1 |
| WLD-08 | Map/minimap with event markers, waypoints and line-of-sight preview of jumps | P0 |

---

## 7. Progression & economy

### 7.1 Currencies

- **Kaasu** (ಕಾಸು, "money") is the soft currency, earned from events, stunts and challenges.
- **Rider XP** raises rider level, which unlocks tricks, event tiers and regions.
- There is no premium currency at 1.0 (see §11).

### 7.2 Events

| Event type | Description |
|---|---|
| **Freestyle Jam** | Score as many points as possible in a timed session in a freestyle zone |
| **Big Air** | Best single trick off a mega-ramp or a natural gap |
| **Supercross / MX Race** | Lap races on built tracks (stadium + outdoor) |
| **Enduro Trail** | Point-to-point race through rough terrain with checkpoints |
| **Hill Climb** | Reach the top of a steep, technical slope |
| **Line Challenge** | Ride a set line, landing every feature in a chain |
| **Pursuit / Tag** | Multiplayer chase (tag the leader) |
| **Daily / Weekly Challenges** | Rotating objectives with leaderboards |

Events are grouped into **tiers** (Local → District → State → National → "Malnad Legend"). Each tier ends with a showcase event against named rival riders.

### 7.3 Bikes & parts

- **Fictional manufacturers** take their names from Karnataka dynasties (they will need trademark clearance): **Hoysala Moto**, **Kadamba Racing**, **Chalukya Works**, **Ganga Performance**.
- **Upgradeable parts:** engine (top end, bottom end), exhaust, intake/airbox, ECU map, gearing, clutch, fork, shock, tyres (per-surface compounds), wheels/rims, brakes, frame/chassis, handlebar/footpegs.
- Each upgrade changes real physics parameters (§4.1 PHY-15), never a hidden "+5% speed" stat.
- **Tuning screen** for suspension clicks, gearing and tyre pressure, with sensible presets for casual players.
- **Cosmetics:** liveries, graphics kits, number plates, rider gear (helmet, goggles, jersey, pants, boots), and celebration emotes. Includes Kannada-themed kits such as Yakshagana-inspired, Mysore silk and Kambala.

### 7.4 Requirements

| ID | Requirement | Priority |
|---|---|---|
| PRG-01 | Rider level, XP curve and unlock table in data | P0 |
| PRG-02 | Event tiers, rewards and rivals | P0 |
| PRG-03 | Garage: buy, upgrade, tune and paint bikes | P0 |
| PRG-04 | ≥ 4 base bikes × 3 classes at 1.0 | P1 |
| PRG-05 | Save system with cloud saves (Steam Cloud / iCloud) | P0 |
| PRG-06 | An economy model spreadsheet balancing reward rate against cost curve, targeting ~30 h to finish all events | P1 |

---

## 8. Multiplayer

### 8.1 Split-screen (local)

| ID | Requirement | Priority |
|---|---|---|
| MPL-01 | 2-player vertical/horizontal split at launch | P0 |
| MPL-02 | 3–4 player quad split | P1 |
| MPL-03 | Each player uses their own controller. Keyboard plus one controller is supported. | P0 |
| MPL-04 | Split-screen supports all event types, free roam, and party modes | P0 |
| MPL-05 | Guest profiles. Player 1 owns the progression, and guests earn cosmetics only. | P1 |
| MPL-06 | Performance: 2P split holds 60 fps on the recommended spec (§9.4), with automatic quality scaling | P0 |

### 8.2 Online

| ID | Requirement | Priority |
|---|---|---|
| NET-01 | Online free roam, up to **16 riders** per session | P0 |
| NET-02 | Online events, up to **8 riders** (races, jams, party modes) | P0 |
| NET-03 | **Crossplay** between Windows and macOS | P0 |
| NET-04 | Friends, invites and parties via Steam and Epic Online Services (EOS). EOS provides cross-store identity. | P0 |
| NET-05 | Matchmaking for quick events by region and skill bracket | P1 |
| NET-06 | Leaderboards for events, challenges and Gaali Points | P0 |
| NET-07 | Voice chat (proximity in free roam, party in events), mute and report | P1 |
| NET-08 | Online split-screen: 2 local players join an online session | P2 |
| NET-09 | Ghosts: race against the best runs of friends and top leaderboard players | P1 |

### 8.3 Netcode approach

- **Topology:** listen-server (host) with relay at launch for low cost, with an architecture that's ready for dedicated servers later (needed for larger sessions or ranked play).
- **Local bike:** client-side prediction with server reconciliation. The bike sim runs on both sides. On a correction, the client replays its inputs from the corrected state (rollback) over a short input history.
- **Remote bikes:** snapshot interpolation (around 100 ms buffer) with extrapolation for short gaps. Rider pose and tricks travel as compact state, not full animation.
- **Tick rate:** 30–60 Hz network snapshots. The physics sim runs at 240 Hz locally.
- **Collisions between riders:** handled on the server, softened for gameplay. A "ghost riders" toggle applies in free roam.
- **Determinism:** exact determinism is not required (no lockstep). The physics code must still be numerically stable and identical in logic on both platforms so prediction errors stay small.
- **Anti-cheat:** server-validated scores for leaderboard events, sanity checks on physics state, and replays attached to top leaderboard entries.

---

## 9. Technology

### 9.1 Engine & codebase decision

The brief allows two separate codebases (one for Windows, one for Mac). **I recommend a single Unreal Engine 5 codebase that targets both platforms.**

| Option | Pros | Cons |
|---|---|---|
| **A. One UE5 project, DX12 + Metal targets (recommended)** | One physics implementation keeps crossplay feel identical. Half the engineering and QA. UE5 has first-class Windows DX12 and macOS Metal support (Apple Silicon). Nanite, Lumen, Niagara, Chaos, World Partition, Online Subsystem, Iris replication and split-screen are built in. | Mac builds need a Mac build machine and Mac-specific profiling. Some high-end features (hardware ray tracing) are Windows-only or scaled down on Mac. |
| B. Two codebases (e.g. UE5 on Windows plus a native Metal engine on Mac) | Max platform-specific optimisation | Physics drift breaks crossplay and feel parity. Roughly 2× the cost and bugs. No real benefit for this product. |
| C. Unity (HDRP on Windows, URP on Mac) | Smaller team ramp, C# | Worse fit for open-world AAA visuals. HDRP on Mac is weaker. Split render pipelines add work. |
| D. Godot 4 | Open source, lightweight | Not yet at the AAA open-world / visual bar |

Platform differences are handled through **per-platform scalability profiles and modules**, not separate code. Any Mac-specific code lives in `Source/MalnadMadness/Platform/Mac`.

**Physics note:** Unreal's Chaos Vehicle is car-oriented. The bike/rider sim (§4) is a **custom C++ module (`MMBikeSim`)** that is engine-agnostic at its core (plain C++ with no UObject dependencies in the inner loop). That makes it unit-testable, deterministic-friendly, and reusable on a dedicated server or in a separate tool. Chaos is still used for world collision queries, props and ragdoll.

### 9.2 Architecture (high level)

```
┌───────────────────────── Game (UE5) ─────────────────────────┐
│  UI (CommonUI/UMG)   Garage   Events   Progression   Online  │
│  ─────────────────────────────────────────────────────────── │
│  Gameplay layer: PlayerController, Rider/Bike Pawn, Tricks,  │
│  Scoring, Camera, Replay, Split-screen viewport manager      │
│  ─────────────────────────────────────────────────────────── │
│  MMBikeSim (custom C++ plugin, fixed 240 Hz)                 │
│    tyre · suspension · drivetrain · rider body · assists     │
│    ↕ terrain queries (Chaos/landscape + surface material map)│
│  ─────────────────────────────────────────────────────────── │
│  Netcode: prediction/rollback for local bike, interpolation  │
│  for remote · Iris replication · EOS/Steam online services   │
│  ─────────────────────────────────────────────────────────── │
│  Rendering: Nanite, Lumen, VSM, Niagara (roost/mud/rain),    │
│  World Partition streaming, deformable terrain (RVT + RT)    │
└──────────────────────────────────────────────────────────────┘
```

### 9.3 Graphics

| ID | Requirement | Priority |
|---|---|---|
| GFX-01 | Windows: DX12, Nanite, Lumen (software and hardware RT), virtual shadow maps, DLSS / FSR / XeSS upscaling, HDR output | P0 |
| GFX-02 | macOS: Metal, Lumen (software), Nanite where supported, MetalFX upscaling, with a tuned scalability profile per Apple Silicon tier | P0 |
| GFX-03 | Deformable mud/sand ruts using runtime virtual textures plus displacement | P1 |
| GFX-04 | Niagara effects: roost, dust, mud spray, water splashes, rain, mist, tyre smoke | P0 |
| GFX-05 | Mud/dirt build-up on the bike and rider over the session, washable at water crossings | P1 |
| GFX-06 | Quality presets (Low/Med/High/Ultra/Custom), FOV slider, frame-rate cap, unlocked fps, ultrawide support | P0 |

### 9.4 Performance & hardware targets

| Tier | Hardware | Target |
|---|---|---|
| Windows Min | GTX 1660 / RX 5600 XT, 6-core CPU, 16 GB RAM, SSD | 1080p Low, 60 fps (upscaled) |
| Windows Recommended | RTX 3070 / RX 6800, 8-core CPU, 16 GB RAM | 1440p High, 60 fps; 2P split at 60 fps |
| Windows Ultra | RTX 4080+ | 4K Ultra, hardware RT, 60+ fps (DLSS) |
| Mac Min | M1 / 16 GB unified memory | 1080p Low, 30 fps locked (60 fps target with MetalFX) |
| Mac Recommended | M3 Pro / M4 Pro or better | 1440p High, 60 fps |

Intel Macs are unsupported. Physics must hold 240 Hz on min spec (budget: ≤ 1.0 ms per sim step for 4 local bikes). Install size target is ≤ 60 GB.

### 9.5 Platforms & distribution

- **Windows:** Steam (primary) and Epic Games Store.
- **macOS:** Steam (Mac) and the Mac App Store (needs App Sandbox / notarisation work, so treat it as P1).
- Controller support: Xbox, PlayStation (DualSense haptics and adaptive triggers on Windows as P1), and generic. Keyboard and mouse fully remappable.

### 9.6 Tooling & pipeline

- Source control: Git plus Git LFS for this repo while the team is small. Move to Perforce once binary assets grow beyond ~50 GB or the team exceeds ~10 people.
- CI: Windows and macOS build agents produce nightly packaged builds plus automated physics unit tests and perf captures on a fixed route.
- Physics regression tests: recorded input sequences are replayed headlessly, and the resulting trajectories are compared against tolerances.
- Telemetry (opt-in): crashes, perf, events played, and where players crash or stop playing.

---

## 10. Controls & UX

- **Gamepad first**, with full keyboard/mouse support.
- Default gamepad mapping: RT throttle, LT front brake, LB/RB rear brake or clutch (configurable), left stick bike lean/steer, right stick rider weight, A + direction for tricks, Y to reset, X to pre-load, D-pad for camera and quick chat.
- Three control presets: **Arcade** (assisted, one-stick), **Pro** (two-stick rider control), **Custom**.
- Tutorial at Garadi HQ: an interactive practice area with a "coach" rider (an Anna/Akka character).
- Accessibility: full remapping, hold-to-toggle options, colour-blind modes, subtitles with size options, camera-shake reduction, slow-mo assist, and a high-contrast HUD.
- UI languages: English and Kannada at launch, with Hindi, Tamil, Telugu, Spanish, Portuguese, German, French and Japanese post-launch.

---

## 11. Monetisation

- **Premium purchase** (target price ₹1,499 / US$29.99, to be validated).
- No pay-to-win: performance parts are never sold for real money.
- Post-launch: paid expansion regions (Hampi, Coorg, Karwar coast) and optional cosmetic packs. Free updates include new events and seasonal challenges.

---

## 12. Audio

- Engine sounds recorded from real 2-stroke and 4-stroke bikes and implemented as granular/RPM-layered audio (MetaSounds), with per-part changes (an exhaust upgrade changes the tone).
- Surface-specific tyre and roost sounds, suspension clunks, and body-impact and crash sounds.
- Soundtrack: a contemporary Kannada and Indian indie mix (rock, hip-hop, electronic fusion) with dynamic intensity tied to combo state. Prefer licensed local artists, and plan a budget for it.
- An announcer/commentator with Kannada, English and Kanglish voice packs.

---

## 13. Cultural & legal considerations

- **Name risk:** "Malnad Madness" echoes *Motocross Madness* (a Microsoft IP). Run a trademark search and get legal review before any public announcement, and keep a fallback title ready. The game must not reuse any Motocross Madness assets, branding, logo style, level designs or UI.
- **Respectful representation:** temple and religious sites appear as backdrop and architecture only. No stunts on or inside shrines, and no deities as obstacles. Review with cultural consultants from Karnataka.
- Fictional dynasty-inspired brand names need a trademark check.
- Kannada text needs proper font shaping (HarfBuzz via UE's text system) and a native-speaker review of slang.
- Real place names (Kodachadri, Jog, Chikmagalur) are used in a stylised way. Check whether any require permission.

---

## 14. Success metrics

| Metric | Target |
|---|---|
| Steam review score | ≥ 85% positive |
| D1 / D7 / D30 retention | 40% / 20% / 10% |
| Median playtime (first month) | ≥ 15 h |
| Share of sessions with any multiplayer | ≥ 30% |
| Crash-free sessions | ≥ 99.5% |
| Mac share of players | Tracked, to inform Mac investment |
| Physics feel score (playtests, §4.2) | ≥ 70% "as good or better" than the benchmark |

---

## 15. Roadmap & milestones

Assumes a core team of ~8–15 people. Durations are rough estimates and will be refined once the prototype phase is done.

| Phase | Duration | Exit criteria |
|---|---|---|
| **0. Pre-production / physics prototype** | 3–4 months | `MMBikeSim` on a greybox terrain: suspension, tyres, rider weight, pre-load and air control feel great. Runs on Windows and Mac. 5 tricks plus a combo system. 2P split-screen proven. |
| **1. Vertical slice** | 4–6 months | One polished 4 km² zone (Coffee Estates) at final visual quality. 25 tricks, 3 event types, garage with upgrades, 2P split-screen, 4P online free roam, perf targets hit on recommended spec. |
| **2. Production (Alpha)** | 9–12 months | Full map greyboxed and partly arted, all event types, full progression, 16P online, crossplay, all bikes |
| **3. Beta / Early Access (optional)** | 3–4 months | Content complete, economy tuned, perf on min spec, localisation, Steam Early Access to gather physics feedback |
| **4. Launch 1.0** | — | Steam (Win/Mac) and EGS |
| **5. Live / expansions** | ongoing | Seasonal challenges, track editor, Hampi expansion |

---

## 16. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| Physics feel doesn't reach AAA bar | Critical | Front-load in Phase 0. Hire or contract a vehicle-physics specialist. Run weekly feel playtests with go/no-go gates. |
| Network prediction for bikes is hard (fast, chaotic motion) | High | Prototype netcode in Phase 0. Keep rider-vs-rider collisions soft or optional. |
| Mac performance or feature gaps | Medium | A Mac build in CI from day one, separate scalability profiles, and a Mac perf owner |
| Open-world scope creep | High | Fixed map budget (km²). Add density, not area. Expansions come post-launch. |
| Name / trademark conflict | Medium | Legal check before announcement and a fallback title (see §13) |
| Cultural missteps | Medium | Consultants plus community playtests in Karnataka |
| Split-screen perf with open-world streaming | Medium | Dedicated split-screen scalability profile and reduced view distance per viewport |

---

## 17. Open questions

1. Team size, budget and target launch window?
2. Self-publish or seek a publisher? (This affects Mac App Store and EGS plans.)
3. Should the 1.0 include a track/park editor, or leave it for post-launch?
4. Do we want any licensed real bikes or pros later, or stay fictional?
5. Is Early Access in or out?
6. Should ranked/competitive online play be in scope for 1.x?

---

## Appendix A — Glossary

| Term | Kannada | Meaning in game |
|---|---|---|
| Malenadu / Malnad | ಮಲೆನಾಡು | "Hill country", the game world |
| Kaasu | ಕಾಸು | Money (soft currency) |
| Gaali | ಗಾಳಿ | Air (the airtime meter) |
| Garadi | ಗರಡಿ | Traditional gym (the hub/HQ) |
| Chennagide | ಚೆನ್ನಾಗಿದೆ | "It's nice" (small combo) |
| Bombaat | ಬೊಂಬಾಟ್ | Fantastic (medium combo) |
| Sakkath | ಸಕ್ಕತ್ | Superb (big combo) |
| Dhool | ಧೂಳ್ | Dust / killer (huge combo) |
| Maga | ಮಗ | Dude (rider banter) |
