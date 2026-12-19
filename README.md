# Swarm Squad: Mission Red / The Hive Mind Rush

E-puck swarm in Webots R2025a. All robots run the same Python controller and use only their own sensors to find the red goal and gather around it.

## Files

```
controllers/swarm_controller/swarm_controller.py   robot controller (every e-puck)
controllers/swarm_logger/swarm_logger.py           Supervisor, logging only
worlds/wake_the_hive.wbt     1 robot, no obstacles
worlds/no_bumping.wbt        5 robots, walls and obstacles
worlds/party_red_spot.wbt    5 robots, random starts
worlds/surprise_party.wbt    goal and obstacles moved
worlds/crowded_hive.wbt      8 robots (bonus)
```

Open a world in Webots (File → Open World) and press Run. The logger prints the number of robots at the goal every second, then PASS or FAIL at the time limit.

## World

- The goal is the only red object: a cylinder with radius 5 cm and height 30 cm, named `DEF GOAL`.
- The floor, walls and obstacles are grey.
- Every robot wears a blue band, so the camera can tell a robot from a wall.
- The robot cameras are 80 × 60 pixels.

## Controller states

| State | What the robot does | LED |
|---|---|---|
| SEARCH | Spins 360° (measured with the wheel encoders), then wanders 2–5 s | green blinking |
| APPROACH | PID on the bearing to the red blob gives ω; v = cruise · cos(bearing) | orange front |
| AVOID | Front IR above `IR_DANGER`: turns away. If a robot is ahead (blue), it picks a random side | orange blinking |
| ESCAPE | Wheels stalled for 1 s or in AVOID for 3 s: backs up, then turns a random angle | orange blinking |
| ARRIVED | At `STOP_DISTANCE` (0.16 m), or blocked within `JOIN_DISTANCE` (0.24 m): stops | green steady |

AVOID overrides SEARCH and APPROACH. ARRIVED robots never move.

Only the green body LED (led8) and the orange front LED (led9) are used. The ring LEDs are red, and other robots would mistake them for the goal.

The camera gives the goal's bearing and its distance:

- bearing = `atan((centre_x − w/2) / f)`
- distance = `f · goal diameter / blob width` (pinhole camera)

## Logger arguments

The logger's `controllerArgs` are `[ "<robots needed>" "<time limit s>" ]`:

- `"4" "180"` is the Party test.
- `"0" "180"` is the No Bumping test: it only checks that no robot is stuck for more than 5 s.

## Exam changes

| Change | How |
|---|---|
| New goal position | Move `GOAL` in the scene tree and save. |
| More robots | Copy and paste an e-puck, and give it a new `name`. |
| Stop closer or further | `STOP_DISTANCE`, `JOIN_DISTANCE` |
| Bigger goal | Change the cylinder radius in the world and `GOAL_RADIUS` in the code. |
| Speed | `CRUISE_SPEED`, `WANDER_SPEED`, `SPIN_SPEED` |
| Avoid earlier | Lower `IR_DANGER` |
| Approach wobbles | Lower `KP` or raise `KD` |
