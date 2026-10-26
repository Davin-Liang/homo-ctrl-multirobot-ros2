# Nearest Formation Position Error Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Replace radial distance-maintenance error with nearest map-frame formation-point position error across the metrics table and experiment chapter.

**Architecture:** Extend the existing MATLAB aggregation script with a pure nearest-offset helper for the four legal map-frame formation points. Retain six output columns by replacing the two distance MAE columns with position-error MAE, then recompute the selected experiment groups and update the chapter to use the corresponding steady-state quantities.

**Tech Stack:** MATLAB readtable/writecell, raw CSV data, Python unittest, Markdown.

## Global Constraints

- Use m_p=4 and radius=1.0 m for every current paper experiment group.
- Define position error as min_j norm([follower_x-leader_x, follower_y-leader_y]-d_j).
- Preserve six metrics: full/steady position MAE, full/steady yaw RMS, full/steady velocity-difference MAE.
- Do not infer or record historical target-index switching.
- Update only the metrics script, focused tests, experiment chapter, and generated editable table files.

---

### Task 1: Add a tested nearest-formation-point metric

**Files:**
- Modify: homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m
- Modify: homo_multirobot_formation_control/test/test_plot_homogeneity_metrics_table.py

**Interfaces:**
- Produces MATLAB function nearest_formation_position_error(leader_x, leader_y, follower_x, follower_y, radius, m_p).
- Returns one nonnegative error per CSV sample.

- [ ] **Step 1: Write the failing static test**

Require these source strings in test_plot_homogeneity_metrics_table.py:

    nearest_formation_position_error
    candidate_offsets
    cos(angles)
    sin(angles)
    min(candidate_errors, [], 2)
    full_position_mae
    steady_position_mae

- [ ] **Step 2: Verify red**

Run:

    python3 -m unittest homo_multirobot_formation_control/test/test_plot_homogeneity_metrics_table.py -v

Expected: FAIL because the helper and renamed fields are absent.

- [ ] **Step 3: Implement the helper and replace distance metrics**

In the MATLAB script add:

    angles = 2.0 * pi * (0:m_p - 1) / m_p;
    candidate_offsets = radius * [cos(angles); sin(angles)];

For every sample build the relative map-frame position and compute its Euclidean residual for all four offsets, then take min(candidate_errors, [], 2). Replace distance_error in read_trial_metrics with this error vector. Return its full and trailing-10-second MAE as metrics one and two. Rename metric variables and Chinese labels to position error.

- [ ] **Step 4: Verify green and commit**

Run the Step 2 command; expected: one passing test. Then:

    git add homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m homo_multirobot_formation_control/test/test_plot_homogeneity_metrics_table.py
    git commit -m "改用最近编队点位置误差"

### Task 2: Regenerate and validate the editable metrics table

**Files:**
- Modify by generation: homo_multirobot_formation_control/robot_traj/real/homogeneity_metrics_table.xlsx
- Modify by generation: homo_multirobot_formation_control/robot_traj/real/homogeneity_metrics_table.csv

**Interfaces:**
- Produces position-error values in the first two metric columns for every nu group.

- [ ] **Step 1: Run MATLAB generation**

Run:

    matlab -batch "run('homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m')"

Expected: Excel and CSV are regenerated with full_position_mae and steady_position_mae headers plus Chinese position-error labels.

- [ ] **Step 2: Check the regenerated CSV**

Run:

    head -n 3 homo_multirobot_formation_control/robot_traj/real/homogeneity_metrics_table.csv
    rg -n "distance|距离" homo_multirobot_formation_control/robot_traj/real/homogeneity_metrics_table.csv

Expected: first two labels use position error; no distance-error label remains.

- [ ] **Step 3: Commit script-produced table files only if the repository policy requests artifacts**

Inspect generated files and commit only if the user explicitly wants the generated XLSX/CSV tracked. Otherwise leave them as user-owned regenerated artifacts.

### Task 3: Recompute paper comparisons and revise the chapter

**Files:**
- Modify: homo_multirobot_formation_control/doc/experiment_chapter_draft.md
- Modify: homo_multirobot_formation_control/test/test_experiment_chapter_draft.py

**Interfaces:**
- Uses epsilon_p for nearest-formation-point position error and epsilon_v for the velocity-error norm.
- Uses steady-state position MAE, yaw RMS, and velocity MAE consistently in X.3, X.4, and X.5.

- [ ] **Step 1: Add the failing document contract**

Require these terms in test_experiment_chapter_draft.py:

    最近编队点位置误差
    epsilon_p
    epsilon_v
    位置误差 MAE

and assert that the chapter no longer claims distance-maintenance error as its primary position metric.

- [ ] **Step 2: Verify red**

Run:

    python3 -m unittest homo_multirobot_formation_control/test/test_experiment_chapter_draft.py -v

Expected: FAIL because the chapter still defines distance error.

- [ ] **Step 3: Update definitions and all stated values**

Replace the X.2 distance-error definition with the nearest-point formula. Write epsilon_v as the norm of the vector velocity error. Recalculate the three steady metrics for all groups cited in X.3, X.4, and X.5 using the same MATLAB/Python formula, update every quoted position number, and replace distance-maintenance wording with position-error wording. Keep the existing yaw and velocity values if the recalculation confirms they are unchanged.

- [ ] **Step 4: Verify factual consistency and commit**

Run:

    python3 -m unittest homo_multirobot_formation_control/test/test_experiment_chapter_draft.py -v
    git diff --check -- homo_multirobot_formation_control/doc/experiment_chapter_draft.md homo_multirobot_formation_control/test/test_experiment_chapter_draft.py

Expected: tests pass and no whitespace errors. Commit:

    git add homo_multirobot_formation_control/doc/experiment_chapter_draft.md homo_multirobot_formation_control/test/test_experiment_chapter_draft.py
    git commit -m "使用最近编队点位置误差分析实验"

