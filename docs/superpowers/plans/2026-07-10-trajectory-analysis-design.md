# Trajectory Tracking Analysis Figure Design

## Goal

Refactor `tools/analyze_trajectory_tracking.py` so one experiment produces a compact, publication-oriented IEEE/Elsevier double-column overview figure without changing the recorder CSV schema.

## Figure Layout

The analysis output contains one `trajectory_tracking_overview.png` figure with a 2x2 layout:

1. TCP position tracking: desired solid lines and actual dashed lines for x/y/z, relative to the initial desired position, in millimetres.
2. TCP orientation tracking: desired solid lines and actual dashed lines for ZYX roll/pitch/yaw, relative to the initial desired orientation, in degrees.
3. Translation error: x/y/z components plus a thicker Euclidean norm, in millimetres, with RMS and peak annotations.
4. Orientation error: roll/pitch/yaw components plus a thicker Euclidean norm, in degrees, with RMS and peak annotations.

The style uses a 7.16 inch double-column width, 8 point typography, a colour-blind-safe palette, restrained grids, panel labels, no overall title, and 600 DPI PNG output.

## Data Semantics

- CSV columns remain `t,x,y,z,roll,pitch,yaw`.
- Desired and actual position curves use the initial desired position as their common visual reference, preserving initial tracking error.
- Desired and actual RPY curves are unwrapped before subtracting the initial desired orientation, preventing false jumps at +/-pi.
- Error curves continue to use `tracking_error.csv`; orientation values are converted from radians to degrees.
- Existing text and CSV summaries remain unchanged.

## Compatibility

- The command-line interface keeps `run_dir`, `--output-root`, `--analysis-dir`, `--no-plots`, and `--show`.
- The default output-root search also recognises `output/output/trajectory_tracking`, which is present in the current host-mounted workspace.
- Matplotlib remains the only optional plotting dependency; no LaTeX or Seaborn dependency is added.

