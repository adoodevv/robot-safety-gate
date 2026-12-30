# Hazard table

What can go wrong, how the gate notices, what it does, and which test shows it. This is a
working table for a prototype, not a certified safety analysis.

Reaction: **slow / pause** resumes by itself once the path has stayed clear for 1 s.
**Stop** needs a person to reset it.

| # | Hazard | How it is noticed | Reaction | Evidence |
|---|---|---|---|---|
| 1 | Person or object in the path | Footprint swept along the commanded curve | Slow / pause | `person_steps_in`, `test_turning_sweep_is_checked` |
| 2 | Person walking into the path | Walking shapes tracked and predicted | Slow / pause | `person_cuts_in`, `test_person_walking_into_path_stops_it_early` |
| 3 | Person lying below the main lidar | Second sensor 0.08 m above the floor | Slow / pause | `missed_person`, `demo.py lying` |
| 4 | Person appears from hiding, very close | Cannot be noticed in time | Brakes as soon as seen | `hidden_person`: **contacts remain** |
| 5 | A sensor stops or lags | Age of the last scan | Stop | `lidar_dropout`, `low_sensor_dropout` |
| 6 | A sensor repeats old data | Identical scans: real ones are noisy | Stop | `lidar_frozen` |
| 7 | A sensor is covered or invalid | Returns from inside the robot, NaN values | Stop | `test_bad_scans_stop` |
| 8 | Odometry stops | Age of the last message | Stop | `test_stale_odometry_stops` |
| 9 | Brakes weaker or motors slower than assumed | Every slowdown is measured | Stop, then longer distances | `crowd_test.py`, `test_weak_brakes_...` |
| 10 | The gate crashes | Separate watchdog process | Zero velocity | `demo.py`, part 4 |
| 11 | The planner goes silent | Age of the last command | Zero velocity | `test_silent_planner_stops_without_latching` |
| 12 | Broken or absurd command | Range and type checks | Stop | `test_invalid_command_stops`, `test_adapter.py` |
| 13 | Restart after an emergency stop | The stop is remembered until a valid reset | Stop | `test_stop_stays_until_valid_reset` |
| 14 | A person steers into someone | Human commands are checked too | Blocks that direction | `test_human_can_back_away_but_not_push_forward` |
| 15 | Someone shouts stop | Their words, as text | Stop | `test_voice.py`, benchmark |
| 16 | Lost link, forged or replayed command | Reported by the robot in its status | Stop | `test_adapter.py`, benchmark |

## Not covered

- Speech recognition itself: a stop order that is misheard never reaches the gate
- Low objects behind the robot, or lower than 0.08 m
- Wheels sliding while the encoders say the robot has stopped
- The gate and the watchdog failing together, or the computer itself freezing. This needs a
  check in the motor controller
- Someone walking into a robot that is already braking
