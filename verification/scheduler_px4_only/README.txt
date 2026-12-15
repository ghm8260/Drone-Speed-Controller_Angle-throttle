Scheduler redistribution experiment

Only the existing 3-iteration saturation/collective-shift loop is excluded in OFF.
CT(J), original motor dynamics, support25 force overlay, normalized output mapping,
collective cap85, individual 0..1 clipping and omega slew limiting are retained.
No controller/PX4 allocator gains or model.sdf physical coefficients are changed.

Default: config/simulation.yaml -> scheduler_redistribution_enabled: false
Controller settings: config/controller.yaml (85%, 1700m brake, 2000m boundary).
Build once after checkout: python3 verification/scheduler_px4_only/build.py
Normal manual run preparation: python3 sitl/prepare.py prepare
Explicit A/B override: python3 sitl/prepare.py prepare --scheduler-redistribution on
Every prepared run records exact source/binary hashes and selected mode.

Full isolated SITL (no hardware, no QGC link, 50m takeoff):
  bash verification/scheduler_px4_only/run_test.sh off
  bash verification/scheduler_px4_only/run_test.sh on
Do not run concurrently with another PX4/Gazebo session.
Harness preserves sitl/latest_run.txt and cleans its own processes.
Distance protection remains enabled and can brake before 1700m.

Analysis: python3 verification/scheduler_px4_only/analyze.py RUN_DIRECTORY
Stop criterion: horizontal speed <=0.1m/s continuously for 1s.
This does not validate real ESC/motor response or real-flight robustness.
