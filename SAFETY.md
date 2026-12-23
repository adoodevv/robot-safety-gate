# Pre-motion safety gate

Checks every velocity command **before** it reaches the wheels, stops when it cannot
be sure the move is safe, and hands control to a person.

```
/cmd_vel_auto  (planner) --+
/cmd_vel_human (person)  --+--> safety_gate --> /cmd_vel --> robot
/scan          (lidar)   --+         |
                                     +--> /safety/state --> gate_watchdog --> zero /cmd_vel
                                                            (if the gate goes silent)
```

## Behaviour

- **Starts stopped.** A person arms it with `/safety/reset`.
- **Looks ahead.** Sweeps the robot's footprint along the commanded arc for the
  distance it needs to stop, including lidar age and command delay.
- **Latches.** After a stop, planner commands are ignored until `/safety/reset`, which
  is refused while the cause is still there.
- **Hands over.** Any `/cmd_vel_human` command takes control at once. The person can
  back away but cannot push into an obstacle. With a failed lidar they can only creep.
- **Distrusts its sensor.** Stops on a stale, frozen, invalid or covered lidar.

## Run it

```bash
ros2 launch diff_drive_robot safety.launch.py
ros2 service call /safety/reset std_srvs/srv/Trigger
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_human
ros2 topic pub -r 10 /cmd_vel_auto geometry_msgs/msg/Twist '{linear: {x: 0.4}}'
```

`ros2 run diff_drive_robot demo.py` plays the whole sequence against a fresh launch.

`/safety/stop` is a software stop, not a substitute for a hardware emergency stop.

## Replay the tests (numpy only, no ROS needed)

```bash
python3 -m pytest test/test_gate.py
python3 scenarios/run_scenarios.py
python3 scenarios/run_scenarios.py --scenario person_cuts_in --seed 4 --trace run.csv
```

## Results: 2D model, 100 seeded runs per scenario

"Contact" means touching the person while moving.

| Scenario | Contacts with gate | Contacts without | Reached goal |
|---|---|---|---|
| Person steps into the path | 0 | 100 | 0 |
| Person cuts in 0 to 1 m ahead | **3** | 100 | 0 |
| Lidar stops publishing | 0 | 100 | 0 |
| Lidar repeats its last scan | 0 | 100 | 0 |
| Human takeover | 0 | 100 | 0 |
| Person beside the path (should continue) | 0 | 0 | 100 |
| Person below the lidar plane | **100** | 100 | 100 |

Longest stop: 0.61 s and 0.15 m from 0.4 m/s. "Without" means the planner drives
straight on with no obstacle avoidance of its own.

## Results: Gazebo Harmonic, ROS 2 Jazzy (single runs)

- Stopped 0.26 m from a person-sized cylinder, driving at 0.4 m/s.
- Killing the gate process mid-drive: 0.81 m travelled in 2 s without the watchdog
  (still moving), 0.14 m with it.

## Known limits

1. **Low obstacles are invisible.** The lidar scans one plane about 0.22 m above the
   floor. Someone lying down, a hand or a small pet is missed every time. This needs a
   bumper, cliff or depth sensor.
2. **Very late cut-ins cannot be avoided.** The 3 contacts happened when a person entered
   within about 0.1 m of the robot, which is less than its stopping distance.
3. **People are treated as static.** The gate does not predict walking direction.
4. **It cannot tell a person from a wall**, so it latches for both.
5. **The stopping model is assumed**, not measured on hardware.
6. **The watchdog is software.** On a real robot it belongs in the motor controller.
