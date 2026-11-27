# DroneHacks 2026 — Complete Engineering & Learning Guide

> **Team Quiet Sparrow — Drone 16 (`skybeta-16`)**
> This guide explains the **entire project end-to-end**: hardware, ROS 2 interfaces, coordinate frames, course maps, the **Classical control loop** (`classical` branch), **World Semantics, Reasoning & Hybrid/PINN flight** (`codex/hybrid-model-flight` branch), **simulator internals**, and **real telemetry analysis**.
>
> **How to use this guide:** Read this document for the complete architectural picture, then work through the **6 interactive Jupyter labs** in [`docs/learning_labs/`](learning_labs/README.md) in order so you can run the math, inspect live grids/entities, and analyze real Drone 16 flight records yourself.

---

## Table of Contents

1. [Project Overview, Repository Structure & Branch Map](#1-project-overview-repository-structure--branch-map)
2. [Hardware, Organizers' Stack (`skybeta-stack`) & Coordinate Frames](#2-hardware-organizers-stack-skybeta-stack--coordinate-frames)
3. [Course Maps & Offline Map Tools (`course_map_tools/`)](#3-course-maps--offline-map-tools-course_map_tools)
4. [The Classical Control Loop (`classical` branch — `drone_code/team_nav/`)](#4-the-classical-control-loop-classical-branch--drone_codeteam_nav)
5. [World Semantics, Semantic Reasoning & Hybrid Flight (`codex/hybrid-model-flight`)](#5-world-semantics-semantic-reasoning--hybrid-flight-codexhybrid-model-flight)
6. [Simulator Internals (`simulator/`)](#6-simulator-internals-simulator)
7. [Real Telemetry & Flight-Testing Workflow (`telemetry/` & `TEST_SEQUENCE.md`)](#7-real-telemetry--flight-testing-workflow-telemetry--test_sequencemd)
8. [Side-by-Side Comparison: Classical vs. World Semantics / Hybrid](#8-side-by-side-comparison-classical-vs-world-semantics--hybrid)
9. [Interactive Learning Labs Roadmap](#9-interactive-learning-labs-roadmap)

---

## 1. Project Overview, Repository Structure & Branch Map

### The Mission
Fly a Sky Beta quadcopter autonomously indoors (no GPS) through a **6.1 m × 6.1 m** obstacle course inside a safety net, staying below the **1.73 m** wall tops, crossing five checkpoints in order, and landing/disarming inside the landing pad:
1. **First corridor** (4 pts)
2. **Maze** — three 0.93 m gaps, exiting through Gate A (7 pts)
3. **Tunnel** — 1.46 m wide × 1.82 m tall × 1.52 m long (10 pts)
4. **Chicane** — through the 0.91 m window (+5 bonus pts) or around through Gate B / side gap (7 pts)
5. **Landing** — touch down and auto-disarm inside the pad's outer ring (7 pts; finishing is worth 35 base pts + up to 20 speed pts)

### One Repository, Multiple Branch Tracks
Everything lives in one GitHub repository (`DroneHacks-Dannie-`), organized into distinct branch tracks:

| Branch track | Primary packages | Purpose |
|---|---|---|
| `classical` (and `explain_classical_control_loop`, `classical-dannie-*`) | `drone_code/team_nav/`, `drone_code/smoke_flights/`, `simulator/`, `course_map_tools/`, `telemetry/` | Team Quiet Sparrow's clean, modular classical robotics stack that flew on `skybeta-16`. |
| `codex/hybrid-model-flight` / `hybrid-run-success` | `refnav/world_model/`, `refnav/reasoning/`, `refnav/dynamics/`, `agentlab/`, `onboard/`, `scenarios/` | Semantic World Model (P1), Semantic Reasoning (I0–I4 / G0–G2), `HybridGateway`, and Adaptive Dynamics / PINN (`physics_11.npz`) full-course Gazebo diagnostic. |
| `main` / `presentation` | Combined root (`onboard/`, `refnav/`, `drone_code/`, `simulator/`, `presentation/`) | Organizers' starter layout merged with team code and presentation materials. |
| `soham-*` | `soham-depth`, `soham-tunnel`, `soham-fullcourse`, etc. | Teammate Soham's parallel navigation work. |
| `hardcoded` | Simplified fallback | Deterministic fallback branch. |

### Folders on the `classical` Branch
- [`drone_code/`](../drone_code/README.md) — Code deployed to the Jetson (`team_nav`, `smoke_flights`, `hardware_checks`) plus laptop deploy/sync scripts. **Never imports simulator code.**
- [`simulator/`](../simulator/README.md) — Mac/Docker simulator running real PX4 1.16.2 + organizers' `flight_interface` + `pretend_*` sensors + Gazebo trial + 3D flight viewer.
- [`course_map_tools/`](../course_map_tools/README.md) — Offline scripts turning the organizers' 3D model and phone LiDAR scan into JSON maps, route plots, and boulder-surprise worlds.
- [`telemetry/`](../telemetry/README.md) — Gzipped flight logs synced from `skybeta-16`.
- [`docs/`](./) — [`ARCHITECTURE.md`](ARCHITECTURE.md), [`READABLE_CODE.md`](READABLE_CODE.md), crash analyses, [`JETSON_MULTI_BRANCH_SWITCHING_PLAYBOOK.md`](JETSON_MULTI_BRANCH_SWITCHING_PLAYBOOK.md), and `docs/from_the_organizers/`.
- [`archive/`](../archive/README.md) — Reference-only copy of the organizers' starter package (`onboard/`, `refnav/`, `main.py`, tutorials).

---

## 2. Hardware, Organizers' Stack (`skybeta-stack`) & Coordinate Frames

### Two Computers on `skybeta-16`
1. **Flight Controller (Pixhawk 6C running PX4 1.16.2):**
   - Runs **EKF2** (Extended Kalman Filter) fusing IMU + cuVSLAM external vision (horizontal XY & yaw: `EKF2_EV_CTRL = 9`) + bottom laser rangefinder (height: `EKF2_HGT_REF = 2`, `EKF2_RNG_CTRL = 1`).
   - Runs cascaded position → velocity → attitude → angular-rate PID controllers at hundreds of Hz to drive the four motors.
   - Controls arming, landing detection, and failsafes.
2. **Companion Computer (Jetson Orin Nano, 6 CPU cores, 7.4 GB RAM, GPU):**
   - Runs the organizers' Docker container **`skybeta-stack`**, which launches:
     - `oakd_vslam` (**cuVSLAM**): tracks visual features from the OAK-D S2 stereo camera (grayscale, 7.5 cm baseline, no IR projector) at ~30 Hz and publishes `/visual_slam/tracking/odometry`.
     - `px4_odom_bridge`: converts cuVSLAM odometry into PX4's `/fmu/in/vehicle_visual_odometry`.
     - **Micro XRCE-DDS Agent**: bridges PX4 uORB topics to ROS 2 (`/fmu/in/*`, `/fmu/out/*`).
     - **`flight_interface`** (organizers' safety gateway): the *only* node allowed to send setpoints to PX4. Enforces velocity/envelope limits and manages the **hand-over**.
     - **Our package (`team_nav`)**: `flight_recorder`, `depth_camera`, and `course_run` (or `practice_flight`).

### The Hand-Over Contract (Why Our Code Never Arms)
A flight program only receives control when **three events happen in sequence**:
1. Our program is already streaming a target position to `flight_interface` (at 10 Hz).
2. The human safety pilot **arms** the drone on the RC transmitter (motors are permitted to spin).
3. The safety pilot flips the RC mode switch to **Position** (must not already be in Position when armed).

`flight_interface` then transitions PX4 into **Offboard** mode. Flipping out of Position or hitting the kill switch immediately takes control back.

### Coordinate Frames (Master This First!)
Every subtle bug in drone software comes from mixing coordinate frames:

| Frame | Axes | Origin | Used By |
|---|---|---|---|
| **PX4 Local (NED)** | `+X` North/Forward, `+Y` East/Right, **`+Z` Down** | PX4 boot/ekf origin | `/fmu/out/vehicle_local_position`, `/fmu/in/trajectory_setpoint` |
| **PX4 Body (FRD)** | `+X` Forward, `+Y` Right, `+Z` Down | Drone center | PX4 IMU, attitude quaternions `(w, x, y, z)` |
| **ROS / cuVSLAM (`odom` / FLU)** | `+X` Forward, `+Y` Left, **`+Z` Up** | Where VSLAM started | `/visual_slam/tracking/odometry`, `flight_interface` targets |
| **Start Frame** | Same axes as FLU (`forward, left, up`) | Launch mark position at takeoff | `flight_steps.py`, `start_frame.py` |
| **Course Map (ENU)** | `+X` East, `+Y` North, **`+Z` Up** | Center of the 6.1 m course `(0, 0, 0)` | `course_map.py`, `live_map.py`, `route_planner.py` |
| **Camera Optical** | `+X` Right, `+Y` Down, `+Z` Forward (depth) | Left stereo camera lens | `depth_camera.py`, `refnav/world_model/observations.py` |

In [`start_frame.py`](../drone_code/team_nav/team_nav/start_frame.py), given the launch mark $\mathbf{p}_{\text{launch}} = (E_0, N_0)$, initial nose heading $\theta_0$ (radians from East toward North; $90^\circ$ = pointing straight North down the first corridor), and slow scan-matching drift correction $\mathbf{d} = (d_E, d_N)$:

$$\mathbf{f} = (\cos\theta_0, \sin\theta_0), \qquad \mathbf{l} = (-\sin\theta_0, \cos\theta_0)$$
$$\mathbf{p}_{\text{course}, xy} = \mathbf{p}_{\text{launch}} + x_{\text{fwd}}\,\mathbf{f} + y_{\text{left}}\,\mathbf{l} + \mathbf{d}, \qquad z_{\text{course}} = z_{\text{up}}$$

Because drift correction $\mathbf{d}$ lives in `StartFrame`, we **never mutate PX4's own position estimate**—we shift the targets we send so PX4 stays smooth.

---

## 3. Course Maps & Offline Map Tools (`course_map_tools/`)

Judges penalize hardcoded routes. Therefore, **zero waypoints live in Python code**. Instead, every run reads:
- A **Course Map JSON** ([`drone_code/team_nav/course_maps/`](../drone_code/team_nav/course_maps/)) — walls (with openings like the window), tubes (the tunnel), low obstacles (boulders), launch mark, landing pad, and checkpoint lines. Every shape carries a mandatory `source` string (`"from the organizers' 3D model"`, `"measured from the phone scan"`, etc.).
- A **Mission JSON** ([`drone_code/team_nav/missions/`](../drone_code/team_nav/missions/)) — ordered list of checkpoints and acceptable lines (e.g., `dronehacks_2026_side_gap_first.json` prefers Gate B to avoid the window-sill laser jump; `dronehacks_2026.json` prefers the window for +5 pts).

Key tools in [`course_map_tools/`](../course_map_tools/README.md):
- `make_map_from_organizers_model.py` → builds `organizers_drawing.json` from the organizers' 3D mesh.
- `make_map_from_phone_scan.py` (with `phone_scan_points.py`, `measure_phone_scan.py`) → aligns the team's `.ply` phone scan and builds `phone_scan_2026-11-06.json` (which caught walls moved 20–73 cm from the drawing).
- `checkpoint_line_rules.py` → derives checkpoint line endpoints geometrically from the surrounding walls so lines move when walls move.
- `draw_planned_routes.py` & `make_boulder_surprise_worlds.py` → renders planned routes and generates adversarial test worlds with moved/added boulders.

---

## 4. The Classical Control Loop (`classical` branch — `drone_code/team_nav/`)

[`course_run.py`](../drone_code/team_nav/team_nav/course_run.py) is the main flight program. It supports two navigation modes:
- **`--navigation live` (default, [`live_flight.py`](../drone_code/team_nav/team_nav/live_flight.py)):** Continuously updates a 2D occupancy map from stereo depth, replans with A*, turns to face its path, and stops immediately if a new obstacle appears.
- **`--navigation map_route` (legacy comparison, [`route_follower.py`](../drone_code/team_nav/team_nav/route_follower.py)):** Plans once at startup and slides a `0.65 m` carrot-on-a-stick along fixed waypoints without yawing.

### The 3-Layer Closed-Loop Architecture

```mermaid
flowchart TB
    subgraph L1["Layer 1: Global Planner (~2 Hz / every 0.5 s)"]
        LP["live_planner.py<br/>8-connected A* on 5 cm LiveMap<br/>Hard room >= 0.35 m | Boulder 40x | Unseen 2x"]
    end

    subgraph L2["Layer 2: Perception, Guidance & Safety (10 Hz / every 0.1 s)"]
        DC["depth_camera.py<br/>OAK-D S2 stereo -> PointCloud2"] --> DM["depth_to_map.py<br/>Time-matched VSLAM pose -> course frame"]
        DM --> WA["wall_alignment.py<br/>2x2 damped least-squares drift fix"]
        WA --> SF["start_frame.py<br/>Updates drift_correction_metres"]
        DM --> LM["live_map.py<br/>5 cm grid: +0.6 hit / -0.5 ray free<br/>+ separate boulder score grid"]
        LM --> LP
        LP --> LN["live_navigation.py<br/>Look-ahead 0.5 m | Turn if >30° | Settle <10 cm<br/>Carrot reflex: min(0.35, free-0.15, seen-0.35)"]
        LM --> LN
        LN --> LF["live_flight.py<br/>Yaw rate limit 15°/s | Depth timeout 1.5 s"]
        RS["run_safety.py<br/>Authority | Touch | Height | VIO | Geofence"] --> FS["flight_steps.py (DroneLink + SafetyWatch)"]
        LF --> FS
    end

    subgraph L3["Layer 3: Organizers' Gateway & PX4 (10 Hz -> 100s Hz)"]
        FS -->|"target_sender.py"| FI["skybeta flight_interface<br/>Envelope limits + 10 Hz stream"]
        FI -->|"/fmu/in/trajectory_setpoint"| PX4["PX4 1.16.2 (Pixhawk 6C)<br/>EKF2 + Pos/Vel/Att/Rate PID"]
    end
```

### Deep Dive into Every Classical Component

#### A. Live Occupancy Grid (`live_map.py`)
- Covers the course in **5 cm squares** (`GRID_SQUARE_METRES = 0.05`).
- Each cell holds a score clamped to `[-2.0, 3.0]`:
  - `> 1.0` (`BLOCKED_SCORE`): occupied at flying height.
  - `< -0.4` (`FREE_SCORE`): seen empty by the camera.
  - Between `-0.4` and `1.0`: unknown.
- Prior map walls start at `PRIOR_WALL_SCORE = 1.5` (blocked, but **3 clear rays** through a moved wall clear it).
- Each depth frame (up to 1,500 points in the flying height band `cruise ± (0.10 + 0.15) m`):
  - Adds `+0.6` (`HIT_SCORE`) at ray endpoints (2 consecutive frames block a cell).
  - Subtracts `-0.5` (`FREE_SCORE_STEP`) along rays up to `0.10 m` before the endpoint.
- Points between `0.15 m` and the flying height band increment `low_obstacle_scores` (boulders).
- Uses `scipy.ndimage.distance_transform_edt` to compute `room_metres()` (clearance to nearest blocked cell) in milliseconds.

#### B. Scan-Matching Drift Correction (`wall_alignment.py`)
cuVSLAM drifts slowly (~1–1.5 cm per metre flown). `WallAlignment` builds a **signed distance field** $D(x, y)$ and its gradient $\mathbf{g} = \nabla D$ from trusted non-sketch, non-opening walls. For all depth points within `1.5 m` of the camera and `0.25 m` of a trusted wall (requiring $\ge 40$ matched points), it solves a **2×2 damped least-squares system**:

$$\left(\sum_i \mathbf{g}_i \mathbf{g}_i^T + \lambda I\right) \Delta \mathbf{d} = -\sum_i D(\mathbf{p}_i)\,\mathbf{g}_i \qquad (\lambda = 0.05)$$

Because $\mathbf{g}_i$ points perpendicular to a wall, a straight corridor only constrains *across-corridor* drift; the damping $\lambda I$ keeps the *along-corridor* correction at zero instead of exploding. Each frame applies `STEP_FRACTION = 0.1` of $\Delta \mathbf{d}$, clamped to `±0.40 m`.

#### C. Global Re-Planner (`live_planner.py`) & Static Planner (`route_planner.py`)
- **Live A\* (`live_planner.py`, every `0.5 s`):**
  - Hard clearance: `ROOM_NEEDED_METRES = 0.35 m` (30 cm prop tip radius + 5 cm margin).
  - Per-metre cost:
    - Base cost `1.0` when clearance $\ge 0.60\text{ m}$, rising linearly to `4.0×` at `0.35 m` (keeps the drone centered in gaps).
    - Multiplied by `40.0×` within `0.20 m` of a boulder (so the drone detours around boulders rather than risking a bottom-laser EKF glitch).
    - Multiplied by `2.0×` in unseen squares.
  - **Outdated-map recovery:** If no path exists with prior walls, it retries with `trust_map_walls=False` (only camera-hit cells count as blocked) so the drone flies up to verify whether a wall moved.
- **Static Planner (`route_planner.py`):** Multi-layer Dijkstra (one grid copy per checkpoint still to clear), path straightening (`STRAIGHTENING_TOLERANCE_METRES = 0.025 m`), straight-through opening crossings (`opening_crossings.py`), and moving corner stops `≥ 0.40 m` away from boulders (`stopping_spots.py`).

#### D. Local Guidance, Turning & Carrot-on-a-Stick Reflex (`live_navigation.py` & `live_flight.py`)
Because PX4 flies proportionally to target distance (~`0.77–0.95 m/s` per metre of target lead):
1. Pick `aim_point` `0.50 m` (`LOOK_AHEAD_METRES`) down the A* path.
2. **Face where you fly:** If `|heading_error| > 30°`, stop at `hold_point` and yaw toward the path. `live_flight.py` rate-limits yaw commands to `15°/s` (drone 16 slid 0.5 m during a `30°/s` turn on 2026-11-08).
3. **Post-turn settle:** After turning, hold until back within `0.10 m` of `hold_point` (max `5.0 s`).
4. **Collision & visibility reflex (runs at 10 Hz without waiting for A\*):**
   $$\text{lead} = \min\big(0.35,\; d_{\text{free}} - 0.15,\; d_{\text{seen}} - 0.35,\; d_{\text{aim}}\big)$$
   If `lead < 0.05 m`, the drone immediately holds and forces an instant replan. If no depth frame arrives for `1.5 s`, `live_flight.py` holds position. If no path exists for `20 s` (even after a 4-quarter-turn look-around), it raises `NoWayForward` and lands.

#### E. Safety Supervisor (`run_safety.py`, `touch_detector.py`, `height_check.py`)
Every `0.1 s` while airborne, `RunSafety.check()` evaluates rules in strict priority order:
1. **Authority lost** (`not control_is_ours` or `not is_armed`) → `CONTROL_LOST` (stop publishing immediately).
2. **Touch detected** (`touch_detector.py`): tilt $> 20^\circ$ (from quaternion $1 - 2(x^2 + y^2) = \cos\phi$) OR total angular rate $> 120^\circ/\text{s}$ for $\ge 0.05\text{ s}$ → `LAND_HERE`.
3. **Height sanity** (`height_check.py`):
   - **PX4 EKF2 laser quirk:** When the bottom laser jumps over a boulder or window sill, PX4's kinematic consistency check can drop the laser if the drone slows below `~0.32 m/s` within the next 6–10 s (unless `EKF2_RNG_K_GATE` is raised). Without the laser, PX4 falls back to a noisy barometer (`EKF2_BARO_NOISE = 3.5 m`).
   - Checks: (a) `CameraHeightCheck` compares PX4 height vs cuVSLAM height (`0.30 m` limit, tightened to `0.15 m` if PX4 drops the laser, for `1.0 s`), (b) raw laser check over clear floor (`0.15 m` limit, simulator), or `LaserUseCheck` on `estimator_status_flags` (faulty → `LAND_HERE`; stopped → warning + tighter camera limit).
4. **Camera tracking freshness:** Silent $> 0.5\text{ s}$ or lost → `HOLD`; after `5.0 s` → `LAND_HERE`.
5. **Target guard (`check_target`):** Refuses any target outside the safety net (with `0.30 m` margin), above wall tops (`1.73 - 0.10 m`), or $> 1.2\text{ m}$ from the drone.

#### F. Push-Down Landing (`flight_steps.py`)
Because `flight_interface` has no `LAND` command, PX4 only auto-disarms after detecting low thrust + zero vertical speed + non-rotating for ~3 s + 2 s disarm delay:
1. Descend at `0.5 m/s` down to `0.3 m`, then gently at `0.35 m/s` (stopping XY corrections below `0.2 m` so sideways push cannot tip the drone).
2. Confirm touchdown (laser within `3 cm` of floor reference + vertical speed near zero for `0.3 s`).
3. Command `1.0 m/s` downward (**push-down**): the floor blocks motion, so PX4 drops motor thrust to minimum in ~1 s instead of ~5 s, cutting total disarm time from **~9.7 s → ~5.5 s**.

---

## 5. World Semantics, Semantic Reasoning & Hybrid Flight (`codex/hybrid-model-flight`)

While `classical` uses a flat 2D occupancy grid, the `codex/hybrid-model-flight` branch builds a **layered semantic + predictive architecture** inside `refnav/` (kept independent of `drone_code/team_nav/`).

### The 4-Layer Separation Principle
`docs/FINAL_HYBRID_INTEGRATION_PLAN.txt` and `docs/semantic_world_model.md` enforce strict separation between four layers:
1. **Immutable reference geometry** (prior course map/point cloud)
2. **Persistent current-run beliefs** (`WorldState` — typed entities that persist beyond the current camera FOV)
3. **Fresh metric collision evidence** (free / occupied / unknown voxels & rays — the *only* authority for collision clearance)
4. **Semantic / topological relationships** (corridors, walls, supported openings/gaps, tunnels)

### A. Semantic World Model (`refnav/world_model/`)

```mermaid
flowchart LR
    OBS["Depth (optical-z) + Synced Pose"] --> VAL["observations.py<br/>Skew <= 0.03s | Age <= 0.5s<br/>Uncertainty & Jump Reset Gate"]
    VAL --> PROJ["DepthFrame Projection<br/>world = R_wb (R_bc p_cam + t_bc) + t_wb"]
    PROJ --> GEO["geometry.py<br/>Vertical planes, wall segments,<br/>supported gaps, corridor hypotheses"]
    PROJ --> RAYS["Bounded Sampled Rays<br/>(deque of 3 recent frames)"]
    GEO --> WS["state.py: WorldState<br/>RLock, Entity IDs, provenance,<br/>belief revision & aging"]
    RAYS --> WS
    WS --> Q["queries.py<br/>entities(), openings(),<br/>conditional clearance + error proxy"]
```

Key engineering details:
- **Strict Sensor & Frame Gate (`observations.py`):** Rejects future timestamps, age `> 0.5 s`, pose skew `> 0.03 s`, invalid `K`, or excessive pose uncertainty ($\sigma_{\text{pos}} + 10\cdot\sigma_{\text{ang}} > 0.25\text{ m}$).
- **Reference Reset Latch (`state.py`):** If frame ID, epoch, clock ID changes unexpectedly, or translation jumps $> 1\text{ m} + 3\text{ m/s}\cdot\Delta t$, `WorldState` latches `reference_reset_required` and refuses to stitch corrupted frames until `reset_reference(frame_id, newer_epoch, clock_id)` is called explicitly.
- **Persistent `Entity` Records (`state.py`):** Each entity tracks `entity_id`, `semantic_type` (wall, opening, corridor, etc.), `geometry`, `frame_id`, `epoch`, `geometric_confidence`, `semantic_confidence`, `status` (`provisional` → confirmed), `observations`, `contradictions`, `evidence`, `missing_evidence`, `relations`, and `connected_regions`.
- **Conservative Error Proxy (`queries.py`):** Geometry error proxy $= \sigma_{\text{pos}} + r \cdot \sigma_{\text{ang}} + 0.08\text{ m}$. Queries explicitly distinguish *observed* vs. *unobserved* space and **refuse to claim safe traversability** from semantics alone.

### B. Semantic Reasoning & Trust Boundary (`refnav/reasoning/`)
- `WorldState` (detached read-only `semantic_snapshot`) + explicit `MissionGoal` → **`build_context()`** (`context.py`) producing an immutable, canonical-JSON **`ReasoningContext`** sealed with a SHA-256 `context_digest`.
  - **`ContextConfig` budgets:** `max_entities = 32`, `max_context_bytes = 16384`, `evidence_limit = 2`, `max_snapshot_age_s = 1.0`, `context_lifetime_s = 0.5`.
  - **Missing-evidence enforcement:** Every `opening` entity automatically receives `PASSAGE_MISSING` (`full_volume_coverage`, `region_connectivity`, `validated_swept_path`, `vehicle_propeller_envelope`, `localization_margin`, `controller_tracking_margin`), and any `safe`/`traversable` claim in the snapshot is rejected (`unsafe_traversability_claim`).
- Passed to a replaceable **`Reasoner`** protocol (`baseline.py` `DeterministicReasoner` G0, `selection.py` G1/G2 with bounded inspection viewpoints in `inspection.py`, or optional `learned.py`):
  - `DeterministicReasoner` ranks `opening` entities (matching `target_entity_id` first, then `current` before `stale`/`uncertain` before `invalidated`, then age/evidence/confidence) and outputs an intent (`observe_more`, `reject_blocked_candidate`, or `insufficient_information`) plus `reason_codes` and `missing_information`, sealed with a SHA-256 `proposal_digest`.
- Outputs an **unvalidated `GoalProposal`**, which must pass independent **`validate_proposal()`** (`validation.py`) and **`bridge.py`** checks (verifying `context_digest`, `proposal_digest`, `WorldReference` match, age limits, no suppressed `missing_evidence`, and blocking evidence consistency).
- **Hard trust boundary:** A semantic `GoalProposal` is **non-executable**. Downstream execution (`hybrid_gateway.py`, `hybrid_execution.py`, `map_assisted_clearance.py`) must independently validate metric clearance, certificate/lease identity, and health before publishing any command.

### C. Adaptive Dynamics & PINN Local Command Selector (`refnav/dynamics/`)
In the 2026-11-08 full-course Gazebo diagnostic (`docs/HYBRID_FULL_COURSE_RESULT.md`, 22 waypoints, 4 checkpoints, 0 contacts):
- **Fixed route** still came from the archived Classical phone map + side-gap-first planner.
- **Model-controlled transit:** Each cycle reads `DroneState` (`LocalNED` position, velocity, yaw, yaw rate) and generates 4 candidate `PositionSetpoint`s (horizontal lead `0`, `0.08`, `0.14`, `0.20 m` toward the goal + up to `0.04 m` vertical correction).
- **Nominal closed-loop physics (`physics.py`, `NominalParameters`):** `position_gain_per_s = 1.2`, `velocity_tau_s = 0.35`, `speed_limits_mps = (1.2, 1.2, 0.7)`, `acceleration_limits_mps2 = (2.0, 2.0, 1.2)`, `yaw_gain_per_s = 2.0`, `yaw_tau_s = 0.18`.
- **Learned Residual MLP (`residual.py`, `physics_11.npz`):** A frozen `17 → 64 → 64 → 4` ReLU+`tanh` MLP (5,572 parameters, trained on synthetic dynamics) takes a 17-feature vector `(vx, vy, vz, ex, ey, ez, vx_ref, vy_ref, vz_ref, ax, ay, az, eyaw, yaw_rate, yaw_ref, yaw_accel, dt)` clipped to `FEATURE_LIMITS`, predicts normalized residuals scaled by `RESIDUAL_LIMITS = (1.0, 1.0, 0.6, 2.0)` (3D accel + yaw accel), and gates each channel by `min(1.0, 4.0 * (|v| + |v_ref|))` so a stationary drone with zero demand gets zero residual.
- Each candidate is rolled out for **30 steps × 0.02 s = 0.6 s** and scored by `terminal_distance + 0.15 × terminal_speed`. The lowest-cost candidate is sent to PX4.

---

## 6. Simulator Internals (`simulator/`)

Because the organizers' Isaac Sim environment requires an x86 Linux PC with an RTX 4080, the team built a fast Docker simulator ([`simulator/README.md`](../simulator/README.md)) that runs on an M1 Mac:

| Component | Real or Pretend? | Implementation |
|---|---|---|
| PX4 1.16.2 + Drone 16 params | **Real** | Built from source with 4 small patches in `simulator/px4_changes/` (publish true pose, lower SIH IMU noise, solid floor, drone 16 motor geometry). |
| MicroXRCEAgent + `flight_interface` + `px4_odom_bridge` | **Real** | Exact organizers' v0.3.2 files in `simulator/organizers_code/`. |
| Physics & IMU | **Pretend** | PX4 SIH (Simulation-in-Hardware) with flat floor only (no wall collision physics). |
| Camera tracking (`cuVSLAM`) | **Pretend** | `pretend_camera_tracking.py`: true pose + delay + jitter + ~1.5 cm/m drift. |
| Bottom laser | **Pretend** | `pretend_bottom_laser.py`: 5 Hz ray-trace (0.1 s latency) against course mesh. |
| Stereo depth | **Pretend** | `pretend_depth_camera.py`: 64 × 40 rays against course mesh with noise. |
| Safety pilot & Referee | **Pretend** | `pretend_remote_control.py` (arm + Position service) and `referee.py` (records touches, checkpoint crossings, finish time, RTF). |

How the simulator's geometry, ray tracing, and grading work under the hood:
- **Procedural Course Mesh (`course_mesh_from_map.py`):** Converts any JSON course map into a Wavefront `.obj` mesh (`write_course_mesh`): walls cut into boxes around openings, the tunnel as a 48-sided oval ring, boulders as upright cylinders, floor markings at `1 mm` height, and the `3.048 m` safety net.
- **2 cm 3D Distance Tables & Sphere Tracing (`course_model.py`):** Precomputes two 2 cm voxel Euclidean distance fields (`scipy.ndimage.distance_transform_edt`): `"everything"` (including the floor, used by the pretend laser and depth camera) and `"obstacles"` (excluding the floor, used by the referee so landing doesn't count as a crash). Ray-casting uses **sphere tracing**: at each step, the ray jumps forward by the local distance-to-nearest-surface value until it hits `< 1 cm`.
- **Propeller Touch & Checkpoint Referee (`referee.py`):** Runs at `30 Hz`. Places 8 sample points around each of the 4 motors (`MOTOR_POSITIONS_METRES = ((0.08, 0.16), (0.08, -0.16), (-0.15, 0.14), (-0.15, -0.14))` with `PROPELLER_RADIUS_METRES = 0.0889 m`). Any point within `TOUCHING_DISTANCE_METRES = 0.01 m` of `"obstacles"` logs a touch (`5.0 s` penalty, 1 s debounce). A checkpoint clears only when **every propeller point** crosses to the far side while the drone center is level with the line.
- **3-Phase Boulder & Height Watch (`boulder_watch.py`):** Tracks time spent above boulders (`2.0 s` max) and PX4 height error against true height under three phases: `0.20 m` allowance during takeoff climb, `0.10 m` during cruise, and ignored once on the floor (`±0.02 m` of launch height) so the push-down disarm doesn't trigger a false failure.

`simulator/gazebo_trial/` also provides a Gazebo environment with rendered camera/depth images, and `simulator/flight_viewer/make_flight_viewer.py` generates an interactive 3D browser playback page.

---

## 7. Real Telemetry & Flight-Testing Workflow (`telemetry/` & `TEST_SEQUENCE.md`)

### Safe Testing Progression ([`drone_code/TEST_SEQUENCE.md`](../drone_code/TEST_SEQUENCE.md))
Always follow the strict ladder on `skybeta-16`:
- **Steps 0–2:** Deploy (`drone_code/install_on_drone_16.sh`), check `./drone.sh status`, enforce `./drone.sh start watch_only` (hand-over `False`).
- **Steps 3–4 (Props OFF):** Table checks (`all_table_checks`) + 5 hand tests (`laser_heights`, `directions`, `touch_tilt`, `tunnel_carry`, `laser_over_step`).
- **Step 5 (Props OFF):** Hand-over verification (`test_flights` + `practice_flight out_and_back`).
- **Steps 6–8 (Props ON, team approval):** `rise_and_land` → `out_and_back` → `TEAM_NAV_RUN_MODE=practice ./drone.sh course_run`.
- **Step 9:** Competition run (`HAND_OVER_ON = True` in `course_run.launch.py`).
- **Steps 10–11:** Return to `watch_only`, then pull & pack logs with `drone_code/sync_telemetry.sh --push`.

### What Lives in `telemetry/skybeta-16/flight_records/`
Each run folder contains gzipped artifacts:
- `events.jsonl.gz` — timestamped human-readable events (stages, warnings, stop reasons, exit codes).
- `drone_condition.csv.gz` — 10 Hz snapshot of every safety input (position, tilt, rotation, PX4 height, laser flags, VIO age).
- `targets.csv.gz` — every `(x, y, z, yaw)` target sent to `flight_interface`.
- `live_navigation.csv.gz` — 10 Hz activity state (`flying`, `turning`, `settling`, `holding`), wanted vs. sent vs. actual heading, drift correction, path length.
- `safety_checks.csv.gz` — `RunSafety` decisions per cycle.
- `topics/*.csv.gz` (in `*_flight_recorder/` folders) — full ROS topic recordings (`/fmu/out/*`, `/visual_slam/*`, `/skybeta/state`).

---

## 8. Side-by-Side Comparison: Classical vs. World Semantics / Hybrid

| Dimension | Classical (`classical` branch) | World Semantics / Hybrid (`codex/hybrid-model-flight`) |
|---|---|---|
| **Primary Map** | 2D 5 cm occupancy grid (`LiveMap`) + separate boulder grid | Typed 3D `Entity` graph (`WorldState`: walls, openings, corridors) + bounded ray batches |
| **Drift Handling** | 2×2 damped least-squares scan matching (`WallAlignment`) in `StartFrame` | Strict skew/uncertainty gates + jump `reference_reset_required` latch + diagnostic ICP |
| **Planning** | 2 Hz 8-connected A* (`live_planner.py`) | Separated `ReasoningContext → Reasoner → GoalProposal` (non-executable) + metric clearance |
| **Local Control** | 10 Hz carrot-on-a-stick + face-where-you-fly + free/seen reflex | 4-candidate 0.6 s rollout scored by physics + 5,572-param residual MLP (`physics_11.npz`) |
| **Safety Boundary** | 10 Hz `RunSafety` + `flight_interface` | Independent `validation.py` + `HybridGateway` + `HeldExecutor` + certificate/lease checks |
| **Qualification** | Flown on real `skybeta-16` (practice & competition runs in `telemetry/`) | Full-course pass in isolated map-assisted Gazebo diagnostic; hardware unqualified |

---

## 9. Interactive Learning Labs Roadmap

Work through the notebooks in [`docs/learning_labs/`](learning_labs/README.md) in order:

1. [`01_frames_and_course_maps.ipynb`](learning_labs/01_frames_and_course_maps.ipynb) — Coordinate frames (`NED`, `FLU`, `ENU`), `StartFrame` math, loading & visualizing real course maps (`sketch_2026-11-08.json` vs `organizers_drawing.json`).
2. [`02_classical_planner_and_follower.ipynb`](learning_labs/02_classical_planner_and_follower.ipynb) — 5 cm clearance grid, multi-checkpoint route planning (`route_planner.py`), boulder keep-off, and simulating the `0.65 m` carrot-on-a-stick (`route_follower.py`).
3. [`03_live_map_drift_and_control_loop.ipynb`](learning_labs/03_live_map_drift_and_control_loop.ipynb) — Live depth ray-casting (`LiveMap`), clearing moved walls, 2×2 scan matching (`WallAlignment`), and stepping `LiveNavigator` through turning, settling, and collision-reflex clamping.
4. [`04_safety_checks_and_pushdown_landing.ipynb`](learning_labs/04_safety_checks_and_pushdown_landing.ipynb) — Quaternion tilt & touch detection, PX4 EKF2 laser drop simulation, `RunSafety` decision priority, and the gentle + push-down landing timeline.
5. [`05_world_semantics_and_reasoning.ipynb`](learning_labs/05_world_semantics_and_reasoning.ipynb) — `WorldState` entities, provenance & belief revision, jump-reset latching, `ReasoningContext → Reasoner → GoalProposal` validation, and the 4-candidate PINN rollout intuition.
6. [`06_telemetry_and_simulator_analysis.ipynb`](learning_labs/06_telemetry_and_simulator_analysis.ipynb) — Loading and plotting real `skybeta-16` gzipped telemetry (`events.jsonl.gz`, `drone_condition.csv.gz`, `targets.csv.gz`, `live_navigation.csv.gz`) and understanding simulator diagnostics.
