# Real Robot Agent Demo Implementation Plan

> **For agentic workers:** Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Deliver scene_001 with actual Isaac robot control, replaceable DeepSeek/Kimi Agent inference, and recordings tied to simulation evidence.

**Architecture:** Preserve baseline protocols and create a v8 integration layer with focused provider, skill, robot, scene and recording modules. Validate pure logic locally, run physics/render checks on the existing server, and keep the original baseline untouched.

**Tech Stack:** Python 3.11+, unittest, NumPy, Isaac Sim 5.1, USD, existing 3DGRUT NuRec export, FFmpeg.

**Spec:** `docs/superpowers/specs/2026-11-13-real-robot-agent-demo-design.md` (approved 2026-11-13).

## Global Constraints

- Per-robot state isolation; no high-frequency LLM control; explicit live/mock/rule_fallback modes.
- Credentials referenced by environment variable only. No live claims without real service receipts.
- Preserve `/home/dataset-assist-0/world-model-orchestration` and `task2-work` baseline; persistent derived artifacts only.
- Daily motion uses wheel/force controllers; pose writes only at spawn/reset.
- Record the actual simulation run and use a single coordinate transform for visual and collision assets.

## Review Focus

1. Provider failure or invalid JSON/tool arguments cannot produce a successful robot action.
2. Concurrent robot sessions and reused action IDs cannot leak state or execute twice.
3. Missing assets, all-black frames and absent model keys must fail visibly before claiming readiness.
4. Negative world coordinates and degenerate vertical camera views must work.
5. A canceled or stale action cannot later complete; distant execution must be rejected.

## Workspace and execution

- Remote isolated worktree: `/home/dataset-assist-0/task2-real-demo`, branch `feature/real-robot-agent-demo`.
- Local source mirror: `D:\Dsh\works\task2-real-demo`; remote authoritative for GPU tests.
- Ledger: `D:\Dsh\works\docs\superpowers\plans\2026-11-13-real-robot-agent-demo-progress.md`.
- Ruling: user explicitly authorized executing the approved design; proceed inline without another method/plan approval round. Use the remote git worktree fallback because app worktree tools operate on local app projects, not this SSH repository.

### Task 1: Provider and mode boundary

Files: create `closed_loop_v8/models.py`, `model_profiles.example.json`, `tests_v8/test_models.py`.
Interface: `ModelProfile.from_env(...)`, `AgentModel.decide(layer,instruction,context,tick=None)` and `AgentModel.turn(messages,tools)`; compatible with current logger contract.

- [ ] Write and run failing tests for missing key, provider parameter differences, URL normalization, actual HTTP payload/response, invalid output and credential-free logs.
- [ ] Implement profile validation, finite HTTP retries, provider options, isolated sessions and explicit modes.
- [ ] Run `python -m unittest discover -s tests_v8 -v`; expect all tests passing. Preserve red/green evidence in ledger.

### Task 2: Scene, camera and robot control

Files: create `closed_loop_v8/geometry.py`, `controllers.py`, `isaac_adapter.py`, `tests_v8/test_geometry_control.py`, `tools_v8/robot_smoke.py`.
Interfaces: `source_to_world(points)`, `camera_quaternion(eye,target,up)` (USD axes), controller state→wheel rates / body wrench; adapter position/move/tick/capture compatible with v7.

- [ ] Write failing tests for transform, camera target projection, degenerate up, steering, hover gravity compensation and parameter bounds.
- [ ] Implement pure helpers; load Carter/Crazyflie USD with complete geometry/material fallback and drive physical joints/body wrench.
- [ ] GPU smoke: actual movement, yaw, stop, hover/waypoint, collision response and nonblack target-visible images; report measured traces, not pose commands.

### Task 3: NuRec conversion and visual alignment

Files: create `tools_v8/prepare_scene.py`, scene config and derived assets under persistent datasets.
Interface: input PLY→NuRec Volume USDZ plus transform/proxy manifest; do not use newer ParticleField-only schema on Isaac5.1.

- [ ] Check existing exporter dependencies in an isolated environment; run a small conversion and render proof before full4M asset.
- [ ] Convert scene_001, apply uniform root transform, regenerate collision/navigation proxy in world coordinates.
- [ ] GPU smoke same-frame splat+robot, correct occlusion and placement; retain failure evidence if asset incompatible.

### Task 4: Stateful actions and actual Agent integration

Files: create `closed_loop_v8/skills.py`, `agent.py`, `isaac_environment.py`, `run_demo.py`, `tests_v8/test_skills_agents.py`.
Interfaces: actions `{action_id,agent_id,task_id,epoch,skill,args}`→status; per-agent `observe/decide/act/feedback` rounds; simulation executes skills on main thread.

- [ ] Failing tests: wrong robot, far execution, duplicate action, ID collision, cancellation, stale epoch, capability restriction, invalid model output and separate contexts.
- [ ] Implement action lifecycle, bounded tool rounds, finite decision budgets, local observations and versioned task state. Physics/render loop continues while model requests wait.
- [ ] Integrate four independent Agents and explicit mock/live entry points; validate missing key before Isaac startup.
- [ ] Run actual four-robot mission with trajectories and completion evidence; scene semantics mark rescue arrival/verification rather than physical carrying.

### Task 5: Recording, validation and handoff

Files: create `closed_loop_v8/recording.py`, `tools_v8/render_video.py`, integration README and verification report.
Interface: one run manifest ties frames, sim_time, pose, actions, A2A/model events and summaries.

- [ ] Test frame/metadata ordering and mode labeling with small fixtures, then implement recording/compositor.
- [ ] Export 1080p actual-run video and preview; inspect keyframes and verify duration/codec plus action/pose provenance.
- [ ] Run pure suite, original protocol checks and local PoC12 tests; final independent code review and fix important findings.
- [ ] Commit verified changes on isolated remote branch, copy source/output locally, record exact remaining live-key dependency.

## Completion boundary

No API key exists. Complete all independent implementation and GPU validation; live DeepSeek/Kimi service acceptance remains pending key configuration. Do not report that blocked acceptance as passing or substitute mock decisions silently.
