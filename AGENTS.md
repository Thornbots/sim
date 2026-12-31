# sim

Read [README](README.md) first; [Constraints](README.md#constraints) lists the traps.

- Accept a result only after the native log checker passes ([invalid runs](README.md#what-makes-a-run-invalid)).
- Never loosen a limit, floor or threshold to pass, and never rerun until green. Judge accuracy
  changes on three repeats; a lockstep timeout invalidates a run.
- Keep the gz physics step at 1 ms.
- Run one suite at a time; ROS topics are shared machine-wide.
- Stop launches with `kill_launch.sh`, never `pkill`; long jobs go through `scripts/agent_job.sh`
  ([Docker skill](../.claude/skills/isaac-ros-docker/SKILL.md#long-jobs-start-detached-wait-once)).
- `src/bench_world.cpp` has its own copy of the lockstep and emulator logic; change both.
- Runtime nodes are C++ CMake executables; Python stays launch adapters and tests.
