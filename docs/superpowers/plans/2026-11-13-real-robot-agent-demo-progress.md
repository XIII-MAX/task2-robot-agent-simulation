# SDD ledger — plan: docs/superpowers/plans/2026-11-13-real-robot-agent-demo.md

2026-11-13: User approved design and requested execution. Implement inline, preserve baseline, keep actual-model acceptance pending user credentials. Remote source and GPU evidence will be mirrored locally.

Ruling: Do not ask for a second approval of the implementation method; the user's explicit execution authorization covers normal reversible implementation and isolated worktree setup. Cost if wrong: an additional isolated branch/directory, with the baseline preserved.

Task 1: complete — model/provider tests RED→GREEN; explicit live/mock boundary, real local HTTP contract, Kimi parameter handling, credential-free receipts.
Task 2: complete — geometry/controller tests RED→GREEN; GPU wheel motion and drone waypoint/hover passed; reset test first failed with AttributeError, then passed in runs/robot_reset_green with measured spawn positions restored.
Task 3: complete — full4M PLY converted to451MB NuRec USDZ with CPU export dependencies in an isolated environment; actual same-renderer scene and robot frames inspected. No CUDA toolkit was installed.
Task 4: complete for independent implementation/GPU acceptance — four actor sessions, MCP-style skills, A2A-style neighbor messages, distance/lease/epoch/idempotency/cancel guards; runs/scene001_physical_demo_03 completed in16.9sim seconds with actual distances1.62/4.05/9.45/6.01m. Live service acceptance still requires user credentials.
Task 5: in progress — 1080p30 video exported from254 recorded frames, inspected; final textured/event-driven run04 and independent code review pending. Pure suite29/29 and original local PoC12/12 passed.

Ruling: User reported robot proportions too large. Scale source scene from3 to5 while keeping physical robot dimensions/inertia unchanged; update all scene/collision/task/camera transforms consistently. Cost if wrong: absolute metric scale remains uncalibrated; visual relative size is now60% of the previous version, explicitly labeled as a demo estimate.
Ruling: Use the point-derived collision surface and a road waypoint verified by actual robot traces; target on the earlier stair edge remained unreachable after proportion correction. Do not relax operation distance. Cost if wrong: this validates a configured route, not arbitrary navigation or a surveyed mesh.
Ruling: Preserve baseline v6/v7 services, and expose v8 through a documented project-specific MCP/A2A-style adapter rather than claiming full protocol certification. Cost if wrong: legacy clients may need the new actor header/tool names; README documents this boundary.
Ruling: Native Isaac shutdown can mask an exception's process exit status. Added a supervising launcher that requires a completed summary and the requested mode, and requires live-model receipts for live acceptance. Cost if wrong: callers must use tools_v8.launch_demo for reliable process-level acceptance.

Remote source commit before review:4dfa60af4a3c33f6eb4982cace133af283e7a377 on feature/real-robot-agent-demo; baseline b8e9815 preserved.

Final review: one independent read-only review completed;8 Important groups were converted to failing regressions and fixed in one pass. Full suite40/40 passed locally and on server; the added40th case covers official USD boolean serialization1/true. No independent re-review was dispatched.
Final: fixed strict tool schema/JSON numeric types; invalid readback fail-closed; stop generation; stable communication IDs/single inbox; camera/failure evidence; required scene+terrain; action-bound provider receipts/live labels; mock authorization isolation — RED→GREEN, suite40/40.
Final: Ruling: provider/model/explanation sidebar is core to the requested visible Agent behavior, so promoted that reviewer minor to Important and included it in the fix pass. Cost if wrong: a small amount of display space.
Final: minor (deferred): custom Y-up with a collinear viewing direction remains unsupported by the generic camera helper; production uses tested Z-up only.
Final: Ruling: reviewer declined GPU visual/occlusion/scale judgment — primary inspected actual frames and final video; retain uncalibrated-scale boundary. Cost if wrong: visual artifacts may remain in source reconstruction despite correct physical traces.
Final: Ruling: credentialed provider behavior was not judged — live acceptance remains pending user keys, with no silent rule substitution in live mode. Cost if wrong: provider/model-specific integration adjustments may be needed after credentials arrive.
Task 5: complete for independent implementation and media delivery — final run06 supervised ACCEPTED,6/6 physical actions,254 synchronized frames,27 neighbor deliveries,40/40 new tests,12/12 PoC tests,8/8 baseline queries. Video1920x1080@30fps16.933s copied locally. Remaining required external input: API key for live service acceptance.
