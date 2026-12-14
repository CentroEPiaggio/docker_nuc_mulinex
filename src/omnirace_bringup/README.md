To run hw:

in mulsbc

```bash
ros2 launch pi3hat_hw_interface moteus_pi3hat_interface.launch.py [... ] omnirace.yaml

```


In NUC:

```bash
ros2 launch omnirace_bringup omnirace_bringup.launch.py record_bag:=true
```

The joystick will not be responsive in terms of twist but will respond to activate and deactivate the motors.

Test controllers (they publish on `/omni_controller/twist_cmd` as soon as they start, no service call; they do not start the manager clock unless the controller is activated through `/omnirace_telemetry/activate`):

```bash
ros2 run omnirace_bringup demo_run_node        # P controller, Kp 2, slows down near each waypoint
ros2 run omnirace_bringup max_speed_node       # full speed, flies through the waypoints, brakes only at the last one
ros2 run omnirace_bringup max_speed_node --ros-args -p v_max:=0.25 -p w_max:=0.5   # first try on the robot
```

`max_speed_node` uses the box limits (0.5 m/s per axis, 0.71 m/s on diagonals, 1 rad/s), switches waypoint at 4 cm / 0.25 rad (score.m: no penalty within 5 cm), stops if the pose is older than 0.3 s. Parameters: `v_max w_max pass_tol theta_tol brake_decel pose_timeout start_index`. Tested only on a kinematic sim with a 0.08 s lag, not yet on the robot.
