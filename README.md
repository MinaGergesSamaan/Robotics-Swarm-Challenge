# Swarm Squad: Mission Red

E-puck robots in Webots R2025a. Every robot runs the same Python controller and uses only its own sensors to find the red goal and gather around it.

## Files

```
controllers/swarm_controller/swarm_controller.py   controller of every e-puck
worlds/wake_the_hive.wbt     1 robot, no obstacles
worlds/no_bumping.wbt        5 robots, walls and obstacles
worlds/party_red_spot.wbt    5 robots, random starts
worlds/surprise_party.wbt    goal and obstacles moved
worlds/crowded_hive.wbt      8 robots (bonus)
```

Open a world in Webots (File > Open World) and press Run.

## States

| State | What the robot does | LEDs |
|---|---|---|
| search | Turns on the spot to look for red, drives forward for 3 s, repeats | orange |
| approach | Keeps the red area in the center of the image and drives forward | orange + green |
| avoid | Turns away from the obstacle, then drives forward for 0.8 s | orange |
| escape | Wheels blocked for 1 s: drives backward | orange |
| arrived | Stops near the goal and stays there | green |

Avoid overrides search and approach. The wider the red area in the image, the closer the goal.

## Changes

| Change | How |
|---|---|
| Move the goal | Move the `GOAL` node in the scene tree and save |
| More robots | Copy and paste an e-puck, change its position and `name` |
| Stop closer / further | Increase / decrease `STOP_WIDTH` and `JOIN_WIDTH` |
| Avoid earlier / later | Decrease / increase `OBSTACLE_THRESHOLD` |
| Speed | `FORWARD_SPEED`, `TURN_SPEED` |
