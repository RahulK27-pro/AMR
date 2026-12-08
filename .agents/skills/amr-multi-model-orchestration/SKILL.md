---
name: amr-multi-model-orchestration
description: >-
  Orchestrate multi-agent debugging, implementation, and verification in AMR-main
  using run_workflow with a 3-tier model split (flash_lite, flash, inherit).
  Use when the user asks to allocate separate agents across nodes/components or run
  a multi-model workflow.
---

# AMR Multi-Model Orchestration Workflow

## 3-Tier Model Allocation
- **Tier 1 — `model="flash_lite"` (Mechanical Checks)**: Use for `py_compile`, `bash -n`, YAML/JSON parsing, `git diff --check`, and single-file grep/line lookups.
- **Tier 2 — `model="flash"` (Manual Data & Discovery)**: Use for multi-step Python CSV/telemetry extraction, log filtering/replay scripts, and multi-file interface/QoS discovery.
- **Tier 3 — `model="inherit"` (Deep Reasoning & Implementation)**: Use for root-cause synthesis, code implementation, unit test authoring, and final cross-node QA. **Never** pass `model="pro"` in `run_workflow` (fails with `unknown model key MODEL_PLACEHOLDER_M531`).

## Workflow Phases
1. **Phase 1 — Discovery / Extraction (`flash` or `flash_lite`, parallel)**:
   - Extract exact line numbers, topic names, QoS profiles, and CSV/log statistics into structured JSON.
2. **Phase 2 — Dedicated Implementation / Analysis (`inherit`, parallel)**:
   - Assign one dedicated agent per component/issue with **strictly disjoint file ownership** (never let two parallel agents edit the same file).
   - Include an explicit **Shared Cross-Node Interface Contract** (topics, message types, state strings, fault clear semantics) in every agent prompt.
   - Require each implementation agent to add or update targeted `pytest` unit tests for its owned component.
3. **Phase 3 — Contract Audit & Full Verification (`flash_lite` -> `inherit`)**:
   - `flash_lite`: Run `python3 -m py_compile` on all modified Python files, `bash -n` on shell scripts, `yaml.safe_load` / `json.load` on configs, `git diff --check`, and topic-spelling contract greps.
   - `inherit`: Run the full test suite and ROS 2 package build:
     ```bash
     python3 -m pytest /home/rahul/AMR/AMR-main/src/agv_navigation/test/ -v
     bash -c "source /opt/ros/jazzy/setup.bash && colcon build --packages-select agv_navigation agv_description"
     ```

## Script Pitfalls to Avoid
- Escape literal braces (`{{` and `}}`) inside Python f-strings in `run_workflow` scripts (e.g., JSON examples or dict literals in prompts).
- Keep all reported paths, line numbers, symbols, and test/build counts strictly grounded in directly observed tool outputs.
