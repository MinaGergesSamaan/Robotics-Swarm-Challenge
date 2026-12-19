# Supervisor used ONLY to log the results. It never moves or steers a robot.
# controllerArgs: <robots needed at the goal> <time limit in s>
# (needed = 0 means the "No Bumping" test: only check that nobody is stuck)

from controller import Supervisor
import math
import sys

RADIUS = 0.25          # m, "at the goal" distance
STUCK_LIMIT = 5.0      # s

needed = int(sys.argv[1])
time_limit = float(sys.argv[2])

supervisor = Supervisor()
time_step = int(supervisor.getBasicTimeStep())
goal = supervisor.getFromDef("GOAL")

robots = []
children = supervisor.getRoot().getField("children")
for i in range(children.getCount()):
    node = children.getMFNode(i)
    if node.getTypeName() == "E-puck":
        robots.append(node)

last_position = [None] * len(robots)
still_time = [0.0] * len(robots)     # how long each robot has not moved
worst_stuck = 0.0
success_time = None
done = False
next_check = 1.0

while supervisor.step(time_step) != -1:
    t = supervisor.getTime()
    if t < next_check:
        continue
    next_check += 1.0                # check once per second

    goal_x, goal_y, _ = goal.getPosition()
    at_goal = 0
    for i in range(len(robots)):
        x, y, _ = robots[i].getPosition()
        distance = math.hypot(x - goal_x, y - goal_y)
        moved = 1.0 if last_position[i] is None else \
            math.hypot(x - last_position[i][0], y - last_position[i][1])
        last_position[i] = (x, y)

        if moved < 0.005:
            still_time[i] += 1.0
        else:
            still_time[i] = 0.0
        if moved < 0.005 and distance <= RADIUS:
            at_goal += 1
        if distance > RADIUS + 0.05:     # stopping at the goal is not "stuck"
            worst_stuck = max(worst_stuck, still_time[i])

    print("t=%.0f  at goal: %d/%d  longest stuck: %.0f s" % (t, at_goal, len(robots), worst_stuck))

    if needed > 0 and success_time is None and at_goal >= needed:
        success_time = t
        print("*** %d robots at the goal after %.0f s ***" % (at_goal, t))

    if not done and t >= time_limit:
        done = True
        if needed > 0:
            passed = success_time is not None
        else:
            passed = worst_stuck <= STUCK_LIMIT
        print("===== RESULT after %.0f s: %s =====" % (time_limit, "PASS" if passed else "FAIL"))
