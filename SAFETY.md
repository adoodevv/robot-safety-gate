# Pre-motion safety gate

Checks every velocity command **before** it reaches the wheels, stops when it cannot
be sure the move is safe, and hands control to a person.

```
/cmd_vel_auto   (planner)      --+
/cmd_vel_human  (person)       --+
/scan           (lidar)        --+--> safety_gate --> /cmd_vel --> robot
/scan_low       (near floor)   --+         |
/odom           (own motion)   --+         +--> /safety/state --> gate_watchdog
/safety/status  (robot status) --+              (zero /cmd_vel if the gate goes silent)
```

## Behaviour

- **Starts stopped.** A person arms it with `/safety/reset`.
- **Looks ahead.** Sweeps the robot's footprint along the commanded arc for the
  distance it needs to stop, including lidar age and command delay.
- **Slows, pauses, resumes.** It picks the fastest share of the command (100, 75, 50 or 25%)
  that leaves 0.8 s to spare. If even that is unsafe it pauses, and resumes once the path has
  stayed clear for 1 s.
- **Latches for faults.** After a sensor, brake, command or emergency-stop fault, or a human
  takeover, planner commands are ignored until `/safety/reset`, which is refused while the
  cause is still there or the robot is still moving.
- **Measures its brakes.** Once recent commands have had time to take effect, a robot still
  going faster than all of them must be slowing at least 70% as hard as assumed. If not, it
  stops, and after a reset uses 90% of the braking it measured.
- **Hands over.** Any `/cmd_vel_human` command takes control at once. The person can
  back away but cannot push into an obstacle. With a failed lidar they can only creep.
- **Distrusts its sensors.** Stops on a stale, frozen, invalid or covered lidar or low
  sensor, and on stale odometry.
- **Predicts walking.** Person-sized shapes are tracked in the odometry frame. One counts as
  walking only if its front and back edges both move steadily the same way, so a leg coming
  into view does not cause a false stop.
- **Obeys robot status.** An emergency stop latches: releasing the button is not enough, a
  valid reset is needed.

## Voice

```bash
ros2 topic pub --once /safety/voice std_msgs/msg/String '{data: "stop, stop!"}'
```

When the words are unclear it stops, because a needless stop costs less than a missed one.

## Robot status

Optional JSON on `/safety/status`, for example:

```bash
ros2 topic pub -r 5 /safety/status std_msgs/msg/String '{data: "{\"estop_pressed\": false, \"link_ok\": true, \"max_speed_mps\": 0.3}"}'
```

Once a robot starts sending status, 1 s of silence stops it. All fields and the naming rules
for adding your own are at the top of
[`interlocks.py`](diff_drive_safety/interlocks.py).

## Run it

```bash
ros2 launch diff_drive_robot safety.launch.py
ros2 service call /safety/reset std_srvs/srv/Trigger
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_human
ros2 topic pub -r 10 /cmd_vel_auto geometry_msgs/msg/Twist '{linear: {x: 0.4}}'
```

`ros2 run diff_drive_robot demo.py` plays the whole sequence against a fresh launch.

`/safety/stop` is a software stop, not a substitute for a hardware emergency stop.

## Design choices

| Choice | Why |
|---|---|
| Pause for obstacles, latch for faults | A robot that needs a reset for every passer-by gets its safety switched off. A fault will not clear by waiting |
| 1 s of clear path before resuming | Someone stepping out of view for a moment does not restart it |
| Sensor age counts as distance | A scan 0.1 s old describes where the robot was, not where it is |
| Watchdog is a separate process | A crash in the gate cannot also stop the check on the gate |
| Low sensor is required | Losing it brings the blind spot back, so it is treated as a fault |
| A single distance reading is assumed to be a person walking closer, at 1.0 m/s | The benchmark gives only a distance, which cannot show what it is |

Results and known limits are in the [README](README.md). Raw numbers are in
[`scenarios/results.json`](scenarios/results.json) and
[`benchmark/results.json`](benchmark/results.json).
