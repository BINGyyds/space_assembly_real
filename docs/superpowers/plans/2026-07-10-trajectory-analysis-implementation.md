# Trajectory Tracking Analysis Figure Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Generate one IEEE/Elsevier-style double-column trajectory tracking overview PNG from the existing three recorder CSV files.

**Architecture:** Keep CSV parsing and metric summaries in the existing script, add small pure data-preparation helpers, and replace the five ad-hoc plotting functions with one coordinated 2x2 figure generator. Validate pure transformations and end-to-end file generation using standard-library `unittest`.

**Tech Stack:** Python 3 standard library, Matplotlib, `unittest`.

## Global Constraints

- Do not change the input CSV schema.
- Output PNG only, at 600 DPI.
- Do not add Python runtime dependencies beyond Matplotlib.
- Preserve the existing command-line arguments and summary files.

---

### Task 1: Lock plotting data semantics and output behavior

**Files:**
- Create: `tools/tests/test_analyze_trajectory_tracking.py`
- Modify: `tools/analyze_trajectory_tracking.py`

**Interfaces:**
- Consumes: three lists of pose rows with `t,x,y,z,roll,pitch,yaw` fields.
- Produces: `prepare_plot_data(desired, actual, error)` and `trajectory_tracking_overview.png`.

- [ ] Add failing tests for relative millimetre/degree conversion, angular unwrapping, nested output-root discovery, and single-figure output.
- [ ] Run `python3 -m unittest tools/tests/test_analyze_trajectory_tracking.py -v` and verify the tests fail because the new behavior is absent.
- [ ] Implement pure plotting-data preparation and nested output-root discovery.
- [ ] Replace existing plot functions with one 2x2 double-column figure writer.
- [ ] Run the unit tests and verify all tests pass.

### Task 2: Verify against repository data

**Files:**
- Modify: `tools/analyze_trajectory_tracking.py` only if verification exposes a defect.

**Interfaces:**
- Consumes: the newest valid run under the discovered trajectory-tracking output root.
- Produces: summaries and `analysis/trajectory_tracking_overview.png`.

- [ ] Run `python3 tools/analyze_trajectory_tracking.py --show` against repository data.
- [ ] Verify PNG dimensions and non-empty file output.
- [ ] Run `python3 -m py_compile tools/analyze_trajectory_tracking.py tools/tests/test_analyze_trajectory_tracking.py`.
- [ ] Run `git diff --check`.
