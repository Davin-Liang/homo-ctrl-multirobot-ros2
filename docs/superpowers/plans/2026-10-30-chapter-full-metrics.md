# Chapter Full-Process Metrics Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Produce reproducible full-process metrics for every recorded Chapter 5 condition without changing source data or existing tail metrics.

**Architecture:** A standalone Python analysis script will encode the already documented trial groups, read each `raw.csv` without resampling, and reproduce the existing metric definitions. It will write a new timestamp-independent report directory containing per-trial data, group summaries, a tail-10-second cross-check, and a Markdown report.

**Tech Stack:** Python 3 standard library, CSV, YAML-compatible metadata inspection, unittest.

## Global Constraints

- Do not change raw experiment files, controller code, configurations, plots, Word documents, or existing tail-10-second result files.
- Use four candidate map-frame offsets at radius 1.0 m and sample standard deviation (`ddof=1`).
- Use all valid rows in each recorded `raw.csv`; do not interpolate, impute, or discard transient samples.

---

### Task 1: Lock metric semantics with tests

**Files:**
- Create: `homo_multirobot_formation_control/test/test_analyze_chapter_full_metrics.py`
- Create: `homo_multirobot_formation_control/scripts/analyze_chapter_full_metrics.py`

**Interfaces:**
- Produces: `position_error`, `wrap_to_pi`, `analyze_rows`, and `CHAPTER_GROUPS`.

- [ ] **Step 1: Write failing tests** for nearest-candidate position, wrapped yaw RMS, velocity-vector MAE, and declared three-trial groups.
- [ ] **Step 2: Run** `python3 -m unittest homo_multirobot_formation_control/test/test_analyze_chapter_full_metrics.py -v`; expected result: import failure before the analysis script exists.
- [ ] **Step 3: Implement the minimum metric helpers** and the immutable manifest of source trial folders.
- [ ] **Step 4: Re-run the unit tests** and require all tests to pass.

### Task 2: Analyze files and emit auditable outputs

**Files:**
- Create: `homo_multirobot_formation_control/scripts/analyze_chapter_full_metrics.py`
- Create at runtime: `homo_multirobot_formation_control/analysis/chapter_full_metrics/`

**Interfaces:**
- Consumes: `raw.csv` and `metadata.yaml` in the documented trial folders.
- Produces: `per_trial_metrics.csv`, `group_full_metrics.csv`, `tail_10s_crosscheck.csv`, and `report.md`.

- [ ] **Step 1: Add a failing test** that validates a synthetic recording and rejects non-monotonic/non-finite input.
- [ ] **Step 2: Run the focused test** and confirm the intended failure.
- [ ] **Step 3: Implement strict CSV validation, full/tail aggregation, and Markdown reporting.**
- [ ] **Step 4: Run unit tests, execute the script, and compare tail summaries against the existing published values.**

