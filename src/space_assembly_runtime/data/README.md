# Sim contact replay data

Copy the fitted simulation trajectory to this directory before running the
`sim_contact_replay_experiment` profile:

```bash
cp /path/to/space_assembly_sim/output/contact_manifold/offline_trajectory_fitted.csv \
  /home/developer/catkin_ws/src/space_assembly_runtime/data/sim_contact_trajectory.csv
```

The CSV must contain `time,x,y,z,qx,qy,qz,qw`. Its poses are interpreted as
simulation `female_T_male`; they are never treated as attachment/TCP poses.
