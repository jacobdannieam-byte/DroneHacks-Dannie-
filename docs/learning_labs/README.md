# DroneHacks 2026 — Interactive Learning Labs

Work through these six Jupyter notebooks **in order** alongside [`../PROJECT_LEARNING_GUIDE.md`](../PROJECT_LEARNING_GUIDE.md). Each lab runs offline on your laptop (only `numpy`, `scipy`, and `matplotlib` are required—no ROS, Docker, or drone hardware needed) and imports the real project code directly.

## The Labs, in Order

| # | Notebook | What You Will Build & Understand |
|---|---|---|
| 1 | [`01_frames_and_course_maps.ipynb`](01_frames_and_course_maps.ipynb) | Coordinate frames (`NED`, `FLU`, `ENU`), `StartFrame` math + drift offsets, loading and plotting real course maps (`sketch_2026-11-08.json` vs `organizers_drawing.json`). |
| 2 | [`02_classical_planner_and_follower.ipynb`](02_classical_planner_and_follower.ipynb) | 5 cm clearance grid, multi-checkpoint Dijkstra planning (`route_planner.py`), boulder keep-off, and simulating a drone chasing the `0.65 m` carrot-on-a-stick (`route_follower.py`). |
| 3 | [`03_live_map_drift_and_control_loop.ipynb`](03_live_map_drift_and_control_loop.ipynb) | The **Classical Live Control Loop**: stereo ray-casting into `LiveMap`, clearing a moved wall, 2×2 damped least-squares drift alignment (`WallAlignment`), and stepping `LiveNavigator` (turning, settling, collision reflex, A* replanning). |
| 4 | [`04_safety_checks_and_pushdown_landing.ipynb`](04_safety_checks_and_pushdown_landing.ipynb) | `RunSafety` 10 Hz supervisor, quaternion tilt & touch detection (`TouchDetector`), PX4's EKF2 laser-drop quirk (`HeightCheck` & `CameraHeightCheck`), geofencing, and the gentle + push-down landing timeline. |
| 5 | [`05_world_semantics_and_reasoning.ipynb`](05_world_semantics_and_reasoning.ipynb) | **World Semantics (`codex/hybrid-model-flight`)**: strict observation/skew/jump-reset gates, `WorldState` typed entities & belief revision, `ReasoningContext → Reasoner → validated non-executable GoalProposal`, and the 4-candidate PINN rollout intuition. |
| 6 | [`06_telemetry_and_simulator_analysis.ipynb`](06_telemetry_and_simulator_analysis.ipynb) | Loading and plotting **real `skybeta-16` flight records** from `telemetry/` (`events.jsonl.gz`, `drone_condition.csv.gz`, `targets.csv.gz`, `live_navigation.csv.gz`) and understanding simulator diagnostics. |

## How to Run

Open any notebook in VS Code / JupyterLab / Antigravity and run cells top to bottom. Every notebook automatically locates the repository root and adds `drone_code/team_nav` to `sys.path`. Lab 5 also automatically detects your local `codex/hybrid-model-flight` worktree if present (and includes a self-contained fallback so every cell still runs on any branch).
