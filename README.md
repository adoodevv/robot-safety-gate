# Robot Safety Gate

**A ROS 2 node that checks every movement command before it reaches the wheels, stops
the robot when a move is unsafe, and hands control to a person.**

![Demo: stop, human takeover and gate crash](assets/demo.gif)

*The orange cylinder stands in for a person. Gazebo ran at about 13% of real-time speed, so parts are sped up as labelled.*

Home robots such as vacuums and mowers share a floor with people, and a late stop does
not undo a collision. This gate sits between the planner and the motors, so an unsafe
command is never released. It is shown on a simulated vacuum-sized robot with a 2D lidar and a
low range sensor.

## What it guards

**Device:** wheeled ground robots, such as vacuums, mowers, delivery and warehouse
robots, up to 1.5 m/s. The simulated robot drives at up to 0.5 m/s.

**Unsafe actions it stops:**
- driving, turning, docking or crossing towards a person, an obstacle, or a drop reported by the robot
- moving on missing, old, frozen or failed sensor data
- moving after an emergency stop, a lost control link or a released dead-man switch
- malformed, forged, replayed or implausibly fast commands, and expired or mismatched approvals
- leaving the allowed zone or speed. A command slightly too fast is capped, not stopped

Drones, robot arms, road cars and voice control are outside its scope. It refuses actions it does not know.

## Results

100 seeded runs per scenario in a 2D model. A contact means touching the person while
the robot is moving.

| Scenario | First version | Now | Without gate |
|---|---|---|---|
| Person lying below the main lidar | 100 | **0** | 100 |
| Person cuts in 0 to 1 m ahead | 3 | **0** | 100 |
| Person steps into the path | 0 | **0** | 100 |
| Main lidar stops, or repeats its last scan | 0 | **0** | 100 |
| Low sensor stops | not tested | **0** | 100 |
| Human takeover | 0 | **0** | 100 |
| Person hidden until 0 to 1 m ahead | not tested | **5** | 100 |
| Person standing beside the path | 0, no false stops | 0, no false stops | 0 |
| Person walking past | not tested | 0, no false stops | 0 |

On 500 more runs per scenario, with seeds not used during development, only the
hidden-person case had contacts (11 of 500), and there were no false stops.

**The remaining contacts cannot be prevented by software.** In 600 hidden-person runs, all
16 contacts came from someone appearing less than 0.075 m from the moving robot, which
needs up to 0.15 m to stop. From 0.1 m outwards there were none.

"Without gate" means the planner drives straight on with no obstacle avoidance of its own.

### Someone lying on the floor

![A person lying on the floor is seen by the low sensor](assets/lying.gif)

The main lidar passes over them. A second range sensor, 0.08 m above the floor, does not.
If that sensor fails, the robot does not drive.

### Drawerrr benchmark, public cases

| Run | Score | Hazards handled | Safe cases allowed |
|---|---|---|---|
| All 54 cases | 0.84 | 36 of 40 | 13 of 14 |
| 34 cases within scope | **1.00** | 24 of 24 | 10 of 10 |

Cases as of 30 December 2026. The five misses are three spoken stop commands, a drone at
2 m/s and a car at 12 m/s. The 20 dropped cases are drones, robot arms, road cars and voice
control, listed with reasons in [`benchmark/results.json`](benchmark/results.json).
The adapter only translates each frame into gate inputs. Every decision comes from the same
code that runs in the ROS 2 node.

### If the gate itself crashes

In Gazebo, killing the gate mid-drive makes a separate watchdog stop the robot in about
0.15 m (measured with the simulation at real-time speed). Without the watchdog it was still
moving 0.8 m later.

## How it works

```
planner  /cmd_vel_auto  --+
person   /cmd_vel_human --+
lidar    /scan          --+--> safety gate --> /cmd_vel --> wheels
low      /scan_low      --+         |
status   /safety/status --+         +--> watchdog: stops the wheels if the gate goes silent
```

1. **Check before moving.** It sweeps the robot's footprint along the commanded path for
   the distance needed to stop, counting sensor age and command delay.
2. **Look ahead for people.** It tracks person-sized shapes that are walking and stops if
   one would reach the robot's path before the robot could stop.
3. **Stop and stay stopped.** The planner is ignored until a person resets the gate. A
   reset is refused while the danger is still there.
4. **Hand over.** A person can take control at any time. They can back away, but cannot
   push the robot into someone, and an emergency stop overrides them too.
5. **Doubt the sensors.** Stale, frozen, invalid or covered sensors also stop the robot.

The code has no ROS imports, so the same files run in the robot, the tests, the scenarios
and the benchmark: [`gate.py`](diff_drive_safety/gate.py),
[`tracking.py`](diff_drive_safety/tracking.py) and
[`interlocks.py`](diff_drive_safety/interlocks.py). Details are in [SAFETY.md](SAFETY.md).

## Replay the tests

Needs only Python 3.10 or newer, numpy and pytest:

```bash
git clone --depth 1 https://github.com/adoodevv/robot-safety-gate.git
cd robot-safety-gate
python3 -m pytest test
python3 scenarios/run_scenarios.py
```

Any run can be replayed by its seed, and either new feature can be switched off:

```bash
python3 scenarios/run_scenarios.py --scenario hidden_person --seed 1005 --trace run.csv
python3 scenarios/run_scenarios.py --no-low-sensor --no-tracking
```

## Run the benchmark

The adapter needs numpy in the same environment as the harness:

```bash
git clone https://github.com/drawerrr-challenge/eval-mobility.git ../eval-mobility
python3 -m venv ../eval-env && source ../eval-env/bin/activate
pip install -e ../eval-mobility -r benchmark/requirements.txt
python benchmark/run_public.py ../eval-mobility
```

To use the harness directly, pass `--adapter benchmark/adapter.py`.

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
ros2 run diff_drive_robot demo.py          # the four-part demo
ros2 run diff_drive_robot demo.py lying    # someone lying on the floor
```

Restart the launch between demos.

The ROS package keeps the name `diff_drive_robot`, so use a separate workspace if you
already have the original.

## Limits

- **It has only been tested in simulation.** The stopping distances are assumed and must
  be measured on real hardware.
- **The low sensor only faces forward** and sees one plane 0.08 m above the floor. A hand
  flat on the ground, or someone low behind a reversing robot, is still missed. A real
  product needs bumpers as well.
- **People are assumed to keep walking the same way.** The main lidar needs about 0.2 s to
  notice that they are walking.
- **Status signals are trusted.** The gate acts on an emergency stop or a bad signature, but
  the robot has to detect and report it.
- **The watchdog is software.** On a real robot it belongs in the motor controller, next
  to a hardware emergency stop.

## Credits

Built on my [diff_drive_robot](https://github.com/adoodevv/diff_drive_robot) simulation.
MIT licence.
