# Hardware registration paper benchmark

Offline replay of the current production C++ PCF/CMR solvers and the paper's
eight-start and gradient controls. It reads frozen pose observations and does
not start ROS nodes or control the robot. Solver sources and inputs are exported
from explicit Git revisions before running, so active checkouts cannot change a run.

The benchmark extension is confined to the exported copy: an optional field mode
for poses-only/zero-gradient controls and CMR residual/group-mean accessors. The
production PCF and CMR solve functions are unchanged. PCA fields reuse the physical
eligibility/PCA intersection; zero-gradient retains the physical mask and normal
ordering; poses-only removes all derivative equations and uses a full-rank K60
least-squares plane. Field training uses the stored hardware ridge (1.0), width
(4.0), centers, direction weights and blend weight. No truth is used in training
or candidate selection.

From the repository root, with the numerical Conda environment available:

```bash
python3 tools/paper_registration_benchmark/make_snapshot.py \
  --data-root ../PCF-Compliant-Docking-Data \
  --output output/paper_registration_run \
  --runtime-root /home/developer/catkin_ws/output/paper_registration_run
conda run -n space-assembly-sim python output/paper_registration_run/prepare_controls.py
docker exec space_assembly_real_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  cd /home/developer/catkin_ws/output/paper_registration_run
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/opt/ros/noetic -DPYTHON_EXECUTABLE=/usr/bin/python3
  cmake --build build -j2
  build/benchmark_registration source/src/space_assembly_estimation/lib/contact_field_models/lotus data/hardware/registration/lotus/inputs.npz accuracy_plan.json accuracy.json
'
conda run -n space-assembly-sim python output/paper_registration_run/summarize_results.py
docker exec space_assembly_real_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  cd /home/developer/catkin_ws/output/paper_registration_run
  build/benchmark_registration source/src/space_assembly_estimation/lib/contact_field_models/lotus data/hardware/registration/lotus/inputs.npz timing_plan.json timing.json
'
conda run -n space-assembly-sim python output/paper_registration_run/summarize_results.py
```

The default CPU pair is logical CPU 6 and SMT sibling 14 on Ryzen 7 9700X. Check
the topology before running on another machine. Both phases use one process and
one numerical thread. Accuracy uses all 60 inputs. Formal timing uses rounds
1/3/5, B01-B12, three repetitions and one complete warmup per method. The original
single-start pair alternates order; controls rotate order. Tables average the
36 per-input medians. Eight-start latency includes all eight solves and the
reported aggregation/selection. Model loading, preparation, warmup, scoring and
file writing are outside the timer. Multi-start diagnostic bookkeeping is part
of the wrapper; it is not a robot-cycle or capture-duration measurement.

Formal runs abort on sustained concurrent CPU workload or scheduling interference
(time-weighted checks over at least five seconds of measured calls),
preserving all collected records. Short SMT-sibling activity is recorded without
per-call rejection; the original median-of-three protocol handles transient desktop
activity. Two preliminary attempts used an additional 10% instantaneous sibling
limit, which was removed before the final complete run; none of their times is
used. A further preliminary attempt stopped on a sub-second desktop-load spike;
per-call load rejection was replaced by the sustained-load check before the final
complete run. Do not mix repetitions from failed runs. Use a new output
file for a new attempt. `summarize_results.py` requires a complete run and verifies
timed results against the same current C++ accuracy replay, not old Python values.
CMR's reported aggregation follows the existing paper rule: choose the one with
lower cohort mean position error; both alternatives remain in the evidence.

The October 16, 2026 run uses production revision
`d14acf627e91b6b0037c5d92d77521a05666f9e7`, GCC 9.4.0, Eigen 3.3.7 and Release
`-O3 -DNDEBUG`, with no fast-math or OpenMP flags. `summarize_results.py` writes
`package/` with `per_input.csv`, `per_start.csv` and `timing.csv` in the layout
of Data's `hardware/registration/lotus/`. This benchmark does not rerun docking trials.
