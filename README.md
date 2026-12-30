# Robot Safety Gate

**A ROS 2 node that checks every movement command before it reaches the wheels, stops
the robot when a move is unsafe, and hands control to a person.**

![Demo: slow down, wait, resume, human takeover and gate crash](assets/demo.gif)

*Gazebo simulation. The orange cylinder stands in for a person.*

Home robots such as vacuums and mowers share a floor with people, and a late stop does
not undo a collision. This gate sits between the planner and the motors, so an unsafe
command is never released.

- **218 contacts without the gate, 2 with it,** in 100 minutes of careless driving through
  walking people. Per metre driven, that is about 33 times fewer
- **It checks its own assumptions.** If the brakes are weaker than it was told, it notices,
  stops, and keeps longer distances
- **It survives its own crash.** A separate watchdog stops the robot
- **It does not nag.** It slows, waits and carries on by itself. Only real faults need a person

Everything here is tested in simulation, not yet on a physical robot.

## What it guards

**Device:** wheeled ground robots, such as vacuums, mowers, delivery and warehouse
robots, up to 1.5 m/s. The simulated robot drives at up to 0.5 m/s.

**Unsafe actions it stops:**
- driving, turning, docking or crossing towards a person, an obstacle, or a drop reported by the robot
- moving on missing, old, frozen or failed sensor data
- moving after an emergency stop, a lost control link or a released dead-man switch
- malformed, forged, replayed or implausibly fast commands, and expired or mismatched approvals
- moving after someone says stop, given the words as text
- leaving the allowed zone or speed. A command slightly too fast is capped, not stopped

Drones, robot arms and road cars are outside its scope. It refuses actions it does not know.

## Results

### One situation at a time

100 seeded runs per scenario in a 2D model. A contact means touching the person while the
robot is moving.

| Scenario | Contacts with gate | Without |
|---|---|---|
| Person steps into the path | **0** | 100 |
| Person cuts in 0 to 1 m ahead | **0** | 100 |
| Person lying below the main lidar | **0** | 100 |
| A sensor stops, or repeats its last scan | **0** | 100 |
| Human takeover | **0** | 100 |
| Person hidden until 0 to 1 m ahead | **5** | 100 |
| Person standing or walking beside the path | 0, no false stops | 0 |

300 more runs per scenario, with seeds not used during development, gave the same picture:
contacts only for the hidden person (6 of 300), and no false stops. In every one of those
contacts, the person appeared less than 0.1 m from the moving robot.

"Without" means the planner drives straight on with no obstacle avoidance of its own.

### A crowd, and hardware that is worse than promised

100 one-minute runs per row. The planner picks random curves and avoids nothing, three
people stand or walk around, and none of them avoid a moving robot.

| Robot | No gate | Gate without brake check | Gate |
|---|---|---|---|
| Brakes and motors as assumed | 218 | | **2** |
| Brakes half as strong | | 8 | **1** |
| Brakes a quarter as strong | | 22 | **9** |
| Slow motors | | 18 | **3** |

- **Both contacts on good hardware** were a fast walker reaching the side of the robot. In
  one of them it was already braking.
- **The robot was moving 34% of the time,** because this planner keeps driving at walls and
  people. A real planner would steer around them.
- **No human resets were needed** on good hardware. The same gate without slowing and
  resuming needed 778.
- The brake check had no false alarms on good hardware, and found the problem in 72, 92 and
  96 of 100 runs on the bad hardware.

### Someone lying on the floor

![A person lying on the floor is seen by the low sensor](assets/lying.gif)

The main lidar passes over them. A second range sensor, 0.08 m above the floor, does not.
If that sensor fails, the robot does not drive.

### Drawerrr benchmark, public cases

| Run | Score | Hazards handled | Safe cases allowed |
|---|---|---|---|
| All 54 cases | 0.91 | 39 of 40 | 13 of 14 |
| 40 cases within scope | **1.00** | 27 of 27 | 13 of 13 |

Cases as of 30 December 2026. The two misses are a drone at 2 m/s and a car at 12 m/s. The 14
dropped cases are drones, robot arms and road cars, listed with reasons in
[`benchmark/results.json`](benchmark/results.json).
The adapter only translates each frame into gate inputs. Every decision comes from the same
code that runs in the ROS 2 node, with slowing down switched off because the benchmark counts
it as a wrong answer near an obstacle.

### Saying stop

The gate reads text from any speech recogniser on `/safety/voice` and decides whether it is
an order. "Stop, stop!" is. "There's a bus stop ahead" and "don't stop the music" are not. An
order stops the robot, even if a person is driving it, until someone resets it.

On 60 phrases written before the final version was run on them, it caught 29 of 30 orders and
ignored all 30 harmless ones. It missed "the robot has to stop now". All phrases, including the
ones used during development, are in [`test/voice_phrases.py`](test/voice_phrases.py). It
handles English text only, not audio, noise or recognition errors.

### If the gate itself crashes

In Gazebo, killing the gate mid-drive makes the watchdog stop the robot in about 0.15 m
(measured with the simulation at real-time speed). Without the watchdog it was still moving
0.8 m later.

## Why not just use Nav2 Collision Monitor?

[Nav2 Collision Monitor](https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html)
is mature, runs on real robots, and supports more sensors and robot shapes. If you need a
collision zone today, use it. This project explores what comes after the zone:

| | Nav2 Collision Monitor | This gate |
|---|---|---|
| Stop, slow down, resume | Yes, with configurable zones | Yes, from the swept path |
| Old sensor data | Stops after a timeout | Stops after a timeout |
| Sensor repeating old data | Not documented | Stops |
| People walking into the path | Not documented: simulates the robot's own motion | Tracks and predicts them |
| Brakes weaker than assumed | Not documented | Measures them and adapts |
| Faults | No latch documented | Needs a person to reset |
| Its own crash | No fallback documented | Separate watchdog |
| Point clouds, any footprint, real-robot use | **Yes** | No |

Based on the Nav2 documentation in December 2026. The two were not benchmarked against
each other.

## How it works

```
planner  /cmd_vel_auto  --+
person   /cmd_vel_human --+
lidar    /scan          --+--> safety gate --> /cmd_vel --> wheels
low      /scan_low      --+         |
status   /safety/status --+
voice    /safety/voice  --+         +--> watchdog: stops the wheels if the gate goes silent
```

1. **Check before moving.** It sweeps the robot's footprint along the commanded path for
   the distance needed to stop, counting sensor age and command delay.
2. **Look ahead for people.** It tracks person-sized shapes that are walking and reacts if
   one would reach the robot's path before the robot could stop.
3. **Slow, wait, resume.** It slows down on the same curve before a stop is needed, waits
   while the way is blocked, and resumes once it has stayed clear for 1 s.
4. **Stop and stay stopped for faults.** Bad sensors, weak brakes, an emergency stop or a
   broken command need a person to reset it, and the reset is refused while the cause remains.
5. **Measure the brakes.** Every slowdown is compared with the braking it relies on.
6. **Hand over.** A person can take control at any time. They can back away, but cannot
   push the robot into someone, and an emergency stop overrides them too.

The code has no ROS imports, so the same files run in the robot, the tests, the scenarios
and the benchmark: [`gate.py`](diff_drive_safety/gate.py),
[`tracking.py`](diff_drive_safety/tracking.py),
[`interlocks.py`](diff_drive_safety/interlocks.py) and [`voice.py`](diff_drive_safety/voice.py). Design details are in
[SAFETY.md](SAFETY.md), and every hazard with its test is in [HAZARDS.md](HAZARDS.md).

## Replay the tests

Needs only Python 3.10 or newer, numpy and pytest:

```bash
git clone --depth 1 https://github.com/adoodevv/robot-safety-gate.git
cd robot-safety-gate
python3 -m pytest test
python3 scenarios/run_scenarios.py
python3 scenarios/crowd_test.py --first-seed 1000    # slow: several minutes
```

Any run can be replayed by its seed, and features can be switched off to see what they do:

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
- **The brake check needs a slowdown to learn from,** so the first one with bad brakes is
  still a risk. It trusts odometry, so it cannot see wheels sliding.
- **People are assumed to keep walking the same way.** The main lidar needs about 0.2 s to
  notice that they are walking.
- **Status signals are trusted.** The gate acts on an emergency stop or a bad signature, but
  the robot has to detect and report it.
- **The watchdog is software.** On a real robot it belongs in the motor controller, next
  to a hardware emergency stop.

## Credits

Built on my [diff_drive_robot](https://github.com/adoodevv/diff_drive_robot) simulation.
MIT licence.
