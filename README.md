# Robot Safety Gate

**A ROS 2 node that checks every movement command before it reaches the wheels, stops
the robot when a move is unsafe, and hands control to a person.**

![Demo: stop, human takeover and gate crash](assets/demo.gif)

*The orange cylinder stands in for a person. Gazebo ran at about 13% of real-time speed, so parts are sped up as labelled.*

Home robots such as vacuums and mowers share a floor with people, and a late stop does
not undo a collision. This gate sits between the planner and the motors, so an unsafe
command is never released. It is shown on a simulated vacuum-sized robot with a 2D lidar.

## Results

100 seeded runs per scenario in a 2D model. A contact means touching the person while
the robot is moving.

| Scenario | Contacts with gate | Contacts without gate |
|---|---|---|
| Person steps into the path | **0** | 100 |
| Person cuts in 0 to 1 m ahead | **3** | 100 |
| Lidar stops publishing | **0** | 100 |
| Lidar repeats its last scan | **0** | 100 |
| Human takeover | **0** | 100 |
| Person beside the path (should keep going) | 0, no false stops | 0 |
| Person lying below the lidar plane | **100: known blind spot** | 100 |

The 3 contacts happened when someone entered within about 0.1 m of the moving robot,
which is less than it needs to stop. "Without gate" means the planner drives straight on
with no obstacle avoidance of its own.

In Gazebo, the robot stops about 0.3 m from a person-sized obstacle. If the gate process
is killed mid-drive, a separate watchdog stops the robot in about 0.15 m
(measured with the simulation at real-time speed). Without the
watchdog it was still moving 0.8 m later.

## How it works

```
planner  /cmd_vel_auto  --+
person   /cmd_vel_human --+--> safety gate --> /cmd_vel --> wheels
lidar    /scan          --+         |
                                    +--> watchdog: stops the wheels if the gate goes silent
```

1. **Check before moving.** It sweeps the robot's footprint along the commanded path for
   the distance needed to stop, counting lidar age and command delay.
2. **Stop and stay stopped.** The planner is ignored until a person resets the gate. A
   reset is refused while the danger is still there.
3. **Hand over.** A person can take control at any time. They can back away, but cannot
   push the robot into someone.
4. **Doubt the sensor.** A stale, frozen, invalid or covered lidar also stops the robot.

The decision logic is in [`gate.py`](diff_drive_safety/gate.py). It has no ROS imports,
so the same code runs in the robot, the tests and the scenarios. Design details are in
[SAFETY.md](SAFETY.md).

## Replay the tests

Needs only Python, numpy and pytest:

```bash
git clone --depth 1 https://github.com/adoodevv/robot-safety-gate.git
cd robot-safety-gate
python3 -m pytest test/test_gate.py
python3 scenarios/run_scenarios.py
```

Any run can be replayed by its seed, including the failures:

```bash
python3 scenarios/run_scenarios.py --scenario person_cuts_in --seed 4 --trace run.csv
```

## Run it in Gazebo

Needs Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher python3-numpy
mkdir -p ~/safety_ws/src && cd ~/safety_ws/src
git clone --depth 1 https://github.com/adoodevv/robot-safety-gate.git
cd .. && source /opt/ros/jazzy/setup.bash
colcon build --packages-select diff_drive_robot --symlink-install
source install/setup.bash
ros2 launch diff_drive_robot safety.launch.py
```

In a second terminal, source both setup files again and run the demo:

```bash
ros2 run diff_drive_robot demo.py
```

The ROS package keeps the name `diff_drive_robot`, so use a separate workspace if you
already have the original.

## Limits

- **Low obstacles are invisible.** The lidar sees one plane about 0.22 m above the floor.
  A real product needs a bumper or depth sensor as well.
- **It has only been tested in simulation.** The stopping distances are assumed and must
  be measured on real hardware.
- **It does not predict where people are walking,** and cannot tell a person from a wall.
- **The watchdog is software.** On a real robot it belongs in the motor controller, next
  to a hardware emergency stop.

## Credits

Built on my [diff_drive_robot](https://github.com/adoodevv/diff_drive_robot) simulation.
MIT licence.
