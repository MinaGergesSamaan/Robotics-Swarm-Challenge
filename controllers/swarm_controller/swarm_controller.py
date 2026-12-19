# Swarm Squad: Mission Red - controller used by every e-puck.
# States: SEARCH -> APPROACH -> ARRIVED, with AVOID and ESCAPE overriding them.

from controller import Robot
import math
import random

# ---------------- constants ----------------
TIME_STEP = 32                 # ms
DT = TIME_STEP / 1000.0        # s
MAX_SPEED = 6.28               # rad/s, wheel
WHEEL_RADIUS = 0.020           # m
AXLE_LENGTH = 0.052            # m, distance between the wheels
CAMERA_OFFSET = 0.03           # m, camera is in front of the robot centre

GOAL_RADIUS = 0.05             # m, radius of the red cylinder in the world
STOP_DISTANCE = 0.16           # m, robot centre to goal centre: stop here
JOIN_DISTANCE = 0.24           # m, blocked but this close: stop too

CRUISE_SPEED = 0.09            # m/s, approach speed
WANDER_SPEED = 0.08            # m/s
SPIN_SPEED = 0.45 * MAX_SPEED  # rad/s, wheel speed when turning on the spot

KP, KI, KD = 2.2, 0.05, 0.15   # PID on the bearing to the goal
OMEGA_LIMIT = 3.0              # rad/s

IR_DANGER = 150                # IR value at about 4-5 cm: start avoiding
IR_CLEAR = 100                 # all front IR below this: way is clear

RED_MIN_ROWS = 4               # a column is "red" if it has this many red pixels
BLUE_MIN_PIXELS = 4            # blue marker pixels in the middle = robot ahead

LOST_TIMEOUT = 1.0             # s without red before searching again
STALL_TIME = 1.0               # s wheels not turning before escaping
AVOID_TIMEOUT = 3.0            # s in AVOID before escaping

# ---------------- devices ----------------
robot = Robot()

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

left_sensor = robot.getDevice("left wheel sensor")
right_sensor = robot.getDevice("right wheel sensor")
left_sensor.enable(TIME_STEP)
right_sensor.enable(TIME_STEP)

ps = []
for i in range(8):
    sensor = robot.getDevice("ps" + str(i))
    sensor.enable(TIME_STEP)
    ps.append(sensor)

camera = robot.getDevice("camera")
camera.enable(TIME_STEP)
width = camera.getWidth()
height = camera.getHeight()
focal = (width / 2.0) / math.tan(camera.getFov() / 2.0)   # focal length in pixels

leds = [robot.getDevice("led" + str(i)) for i in range(10)]


# ---------------- helper functions ----------------
def set_wheels(left, right):
    # scale both wheels together so the turn is kept (Lab 5 saturation)
    biggest = max(abs(left), abs(right))
    if biggest > MAX_SPEED:
        left = left * MAX_SPEED / biggest
        right = right * MAX_SPEED / biggest
    left_motor.setVelocity(left)
    right_motor.setVelocity(right)
    return left, right


def drive(v, omega):
    # differential drive: body speeds -> wheel speeds (Lab 5)
    left = (v - omega * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    right = (v + omega * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    return set_wheels(left, right)


def look():
    # returns (goal_seen, bearing, distance, robot_ahead)
    image = camera.getImage()
    red_count = [0] * width
    blue_count = 0
    for x in range(width):
        for y in range(height):
            r = camera.imageGetRed(image, width, x, y)
            g = camera.imageGetGreen(image, width, x, y)
            b = camera.imageGetBlue(image, width, x, y)
            if r > 110 and r > 3.5 * g and r > 3.5 * b:
                red_count[x] += 1
            elif b > 110 and b > r + 60 and b > g + 30 and width * 0.2 < x < width * 0.8:
                blue_count += 1
    robot_ahead = blue_count >= BLUE_MIN_PIXELS

    red_columns = [x for x in range(width) if red_count[x] >= RED_MIN_ROWS]
    if len(red_columns) == 0:
        return False, 0.0, 0.0, robot_ahead

    blob_width = red_columns[-1] - red_columns[0] + 1
    centre_x = (red_columns[0] + red_columns[-1]) / 2.0
    bearing = -math.atan((centre_x - width / 2.0) / focal)        # + = goal on the left
    distance = focal * 2 * GOAL_RADIUS / blob_width + CAMERA_OFFSET  # pinhole camera
    return True, bearing, distance, robot_ahead


def show_state(state):
    # only the green body LED (led8) and the orange front LED (led9) are used:
    # the ring LEDs are red and other robots would take them for the goal
    blink = int(robot.getTime() * 2) % 2
    if state == "SEARCH":
        leds[8].set(blink)      # green blinking
        leds[9].set(0)
    elif state == "APPROACH":
        leds[8].set(0)
        leds[9].set(1)          # orange front
    elif state == "ARRIVED":
        leds[8].set(1)          # green steady
        leds[9].set(0)
    else:                       # AVOID or ESCAPE
        leds[8].set(0)
        leds[9].set(blink)      # orange blinking


# ---------------- state variables ----------------
state = "SEARCH"
state_time = 0.0
search_phase = "spin"
turned = 0.0                    # angle turned so far (from the encoders)
turn_target = 2 * math.pi
spin_dir = 1                    # +1 = left, -1 = right
wander_end = 0.0
wander_curve = 0.0
lost_time = 0.0
last_bearing = 0.0
stall_time = 0.0
clear_time = 0.0
avoid_dir = 1
escape_end = 0.0
integral = 0.0
previous_error = 0.0
cmd_left = cmd_right = 0.0
prev_left = prev_right = 0.0
first_step = True


def change_state(new_state):
    global state, state_time, integral, previous_error
    print(robot.getName(), robot.getTime(), state, "->", new_state)
    state = new_state
    state_time = 0.0
    integral = 0.0              # reset PID memory (Lab 5)
    previous_error = 0.0


def start_spin(direction, angle):
    global search_phase, spin_dir, turned, turn_target
    search_phase = "spin"
    spin_dir = direction
    turned = 0.0
    turn_target = angle


# ---------------- main loop ----------------
while robot.step(TIME_STEP) != -1:
    state_time += DT

    # wheel encoders: measured wheel speeds and how much we turned (Lab 3)
    left_pos = left_sensor.getValue()
    right_pos = right_sensor.getValue()
    if first_step:
        prev_left, prev_right = left_pos, right_pos
        first_step = False
    left_speed = (left_pos - prev_left) / DT
    right_speed = (right_pos - prev_right) / DT
    d_theta = (right_pos - prev_right - (left_pos - prev_left)) * WHEEL_RADIUS / AXLE_LENGTH
    prev_left, prev_right = left_pos, right_pos

    ir = [s.getValue() for s in ps]
    front = max(ir[0], ir[1], ir[6], ir[7])
    goal_seen, bearing, distance, robot_ahead = look()

    # stuck: wheels are told to turn but the encoders say they do not
    commanded = max(abs(cmd_left), abs(cmd_right))
    measured = max(abs(left_speed), abs(right_speed))
    if state != "ARRIVED" and commanded > 1.0 and measured < 0.25 * commanded:
        stall_time += DT
    else:
        stall_time = 0.0
    if stall_time > STALL_TIME and state != "ESCAPE":
        change_state("ESCAPE")
        escape_end = robot.getTime() + 0.6

    # proximity warning overrides searching and approaching
    if front > IR_DANGER and (state == "SEARCH" or state == "APPROACH"):
        if goal_seen and distance <= JOIN_DISTANCE:
            change_state("ARRIVED")          # blocked near the goal: join the group
        else:
            left_side = max(ir[5], ir[6], ir[7])
            right_side = max(ir[0], ir[1], ir[2])
            if robot_ahead:
                avoid_dir = random.choice([-1, 1])   # two robots: break the tie
            elif left_side > right_side:
                avoid_dir = -1                       # obstacle on the left: turn right
            else:
                avoid_dir = 1
            clear_time = 0.0
            change_state("AVOID")

    # ---------- states ----------
    if state == "SEARCH":
        if goal_seen:
            change_state("APPROACH")
        elif search_phase == "spin":
            cmd_left, cmd_right = set_wheels(-spin_dir * SPIN_SPEED, spin_dir * SPIN_SPEED)
            turned += abs(d_theta)
            if turned >= turn_target:
                search_phase = "wander"
                wander_end = robot.getTime() + random.uniform(2.0, 5.0)
                wander_curve = random.uniform(-0.6, 0.6)
        else:
            cmd_left, cmd_right = drive(WANDER_SPEED, wander_curve)
            if robot.getTime() >= wander_end:
                start_spin(random.choice([-1, 1]), 2 * math.pi)

    elif state == "APPROACH":
        if not goal_seen:
            lost_time += DT
            cmd_left, cmd_right = drive(CRUISE_SPEED * 0.5, 2.0 * last_bearing)
            if lost_time > LOST_TIMEOUT:
                change_state("SEARCH")
                start_spin(1 if last_bearing > 0 else -1, 2 * math.pi)
        elif distance <= STOP_DISTANCE:
            change_state("ARRIVED")
        else:
            lost_time = 0.0
            last_bearing = bearing
            # PID on the bearing error -> angular velocity (Lab 5)
            integral = max(-0.5, min(0.5, integral + bearing * DT))
            derivative = (bearing - previous_error) / DT
            previous_error = bearing
            omega = KP * bearing + KI * integral + KD * derivative
            omega = max(-OMEGA_LIMIT, min(OMEGA_LIMIT, omega))
            v = CRUISE_SPEED * max(0.0, math.cos(bearing))   # turn first, then drive
            cmd_left, cmd_right = drive(v, omega)

    elif state == "AVOID":
        if goal_seen and distance <= JOIN_DISTANCE:
            change_state("ARRIVED")
        elif state_time > AVOID_TIMEOUT:
            change_state("ESCAPE")
            escape_end = robot.getTime() + 0.6
        else:
            if front < IR_CLEAR:
                clear_time += DT
            else:
                clear_time = 0.0
            if clear_time > 0.25:
                if goal_seen:
                    change_state("APPROACH")
                else:
                    change_state("SEARCH")
                    search_phase = "wander"            # first move away from the obstacle
                    wander_end = robot.getTime() + random.uniform(1.0, 2.5)
                    wander_curve = 0.0
            elif max(ir[0], ir[7]) > IR_DANGER:
                cmd_left, cmd_right = set_wheels(-avoid_dir * SPIN_SPEED, avoid_dir * SPIN_SPEED)
            else:
                cmd_left, cmd_right = drive(0.04, 1.5 * avoid_dir)

    elif state == "ESCAPE":
        if robot.getTime() < escape_end and max(ir[3], ir[4]) < IR_DANGER:
            cmd_left, cmd_right = set_wheels(-0.5 * MAX_SPEED, -0.5 * MAX_SPEED)  # back up
        else:
            stall_time = 0.0
            change_state("SEARCH")
            start_spin(random.choice([-1, 1]), random.uniform(0.6, 1.1) * math.pi)

    elif state == "ARRIVED":
        cmd_left, cmd_right = set_wheels(0.0, 0.0)    # stay still, never push

    show_state(state)
