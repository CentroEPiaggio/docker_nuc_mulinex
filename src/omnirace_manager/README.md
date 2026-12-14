# omnirace_manager

Live race telemetry for Omnirace.

- `omnirace_telemetry` publishes JSON on `/omnirace_telemetry` (state, time, penalty points, waypoint n/32, pose, course).
  Time and penalty are two separate scores; the penalty is summed only at the end (`penalties` is `null` until the run is finished and scored, 2 s after the last waypoint). Rules are those of `LEADERBOARD/score.m` (0.2 m / 0.3 rad, penalty `floor(min error cm - 5)`, time to the last waypoint).
  IDLE -> READY (robot on the start pose for 5 s) -> STARTED -> FINISHED. The run and its clock start when the controller is activated *through* `/omnirace_telemetry/activate`, a `SetBool` service identical to `/omni_controller/activate_srv` that forwards the call and starts the run if the robot is on the start pose (`ros2 service call /omnirace_telemetry/activate std_srvs/srv/SetBool "data: true"`, or the dashboard button). To use the joystick, remap its client: `--ros-args -r /omni_controller/activate_srv:=/omnirace_telemetry/activate`. A call made directly to the controller service does not start the clock. `start_on_command:=true` restores the old start at the first non-zero command. Reset: `ros2 service call /omnirace_telemetry/reset_state std_srvs/srv/Trigger`.
- Rosbag: you start and stop it (`ros2 service call /omnirace_telemetry/start_bag std_srvs/srv/Trigger`, `.../stop_bag`, or the
  start/stop bag button on the dashboard). Bags go to `~/mulinex_ws/bags` (`bag_dir`); one bag can hold several runs.
  Name `<date>_<team>_run<N>_<time>s_<pts>pts` (`_ABORTED_<reason>` if the run was aborted, `_norun` if none). `record_bag:=false` disables it.
  Penalties are frozen 2 s after the last waypoint (`score_window`), the bag keeps recording meanwhile.
- Dashboard (`dashboard/index.html`, light theme, 2D and 3D views, no internet needed: three.js is in `dashboard/vendor`): `http://<robot-ip>:8000`, rosbridge on port 9091. `?ros=host:port` overrides.
- `ros2 launch omnirace_manager omnirace_manager.launch.py use_sim_time:=true` in Gazebo.
- Race day: the base launch (`ros2 launch omnirace_bringup omnirace_bringup.launch.py drive:=true activate_srv:=/omnirace_telemetry/activate`) starts Qualisys and the joystick; the manager is a separate launch (`ros2 launch omnirace_manager omnirace_manager.launch.py team_name:="Team Rocket"`). With `activate_srv` pointing to the manager, the joystick activate button also starts the run clock; without it the button talks to the controller directly and no run is started. Start the manager before pressing the button.
- Check after the race: `ros2 run omnirace_manager check_bag <bag folder>` (or the "check bag" dashboard button, after stopping the bag) recomputes the official score from the bag with the rules of `score.m` and compares it with the live one; a bag with several runs is checked run by run. It writes `check_report.txt` in the bag folder.
- Tests: `python3 -m pytest test`.
