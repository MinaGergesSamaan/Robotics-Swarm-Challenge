from controller import Robot
import random

OBSTACLE_THRESHOLD = 150    # proximity value at about 4 cm
STOP_WIDTH = 60             # red width in pixels: close to the goal, stop
JOIN_WIDTH = 45             # red width in pixels: near the goal but blocked, stop
KP = 1.5                    # steering gain
FULL_TURN = 8.2             # wheel rotation (rad) for a 360 degree turn on the spot
FORWARD_TIME = 3.0          # s, forward time between two search turns
AVOID_TIME = 0.8            # s, forward time after an obstacle is cleared
STUCK_TIME = 1.0            # s, wheels not turning
ESCAPE_TIME = 1.0           # s, backward time

robot = Robot()
TIME_STEP = int(robot.getBasicTimeStep())

# Motors
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
MAX_SPEED = left_motor.getMaxVelocity()
FORWARD_SPEED = 0.7 * MAX_SPEED
TURN_SPEED = 0.45 * MAX_SPEED
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# Wheel position sensors
left_sensor = robot.getDevice("left wheel sensor")
right_sensor = robot.getDevice("right wheel sensor")
left_sensor.enable(TIME_STEP)
right_sensor.enable(TIME_STEP)

# Proximity sensors
sensors = []
for i in range(8):
    sensor = robot.getDevice(f"ps{i}")
    sensor.enable(TIME_STEP)
    sensors.append(sensor)

# Camera
camera = robot.getDevice("camera")
camera.enable(TIME_STEP)
width = camera.getWidth()
height = camera.getHeight()

# LEDs (the other LEDs are red, like the goal, so they are not used)
green_led = robot.getDevice("led8")
orange_led = robot.getDevice("led9")

state = "search"
turn_start = 0.0
turn_target = FULL_TURN
forward_end = 0.0
avoid_direction = 1         # 1 = turn left, -1 = turn right
avoid_end = 0.0
escape_end = 0.0
stuck_time = 0.0
last_left = 0.0
last_right = 0.0

while robot.step(TIME_STEP) != -1:
    time = robot.getTime()

    # Proximity sensors: 0, 1, 2 are on the right and 5, 6, 7 on the left
    values = []
    for sensor in sensors:
        values.append(sensor.getValue())
    right_value = max(values[0], values[1], values[2])
    left_value = max(values[5], values[6], values[7])
    obstacle = right_value > OBSTACLE_THRESHOLD or left_value > OBSTACLE_THRESHOLD

    # Camera: find the image columns that contain red
    image = camera.getImage()
    red_columns = []
    for x in range(width):
        for y in range(height):
            red = camera.imageGetRed(image, width, x, y)
            green = camera.imageGetGreen(image, width, x, y)
            blue = camera.imageGetBlue(image, width, x, y)
            if red > 110 and red > 3.5 * green and red > 3.5 * blue:
                red_columns.append(x)
                break

    red_width = 0
    if len(red_columns) > 0:
        red_width = red_columns[-1] - red_columns[0] + 1
        red_center = (red_columns[0] + red_columns[-1]) / 2

    # Wheel position sensors: the robot is stuck if the wheels do not turn
    left_position = left_sensor.getValue()
    right_position = right_sensor.getValue()
    if abs(left_position - last_left) < 0.01 and abs(right_position - last_right) < 0.01:
        stuck_time += TIME_STEP / 1000
    else:
        stuck_time = 0.0
    last_left = left_position
    last_right = right_position

    # Choose the state
    if state == "arrived":
        pass
    elif red_width >= STOP_WIDTH or (obstacle and red_width >= JOIN_WIDTH):
        state = "arrived"
    elif stuck_time > STUCK_TIME:
        state = "escape"
        escape_end = time + ESCAPE_TIME
        stuck_time = 0.0
    elif state == "escape" and time < escape_end:
        pass
    elif obstacle:
        if state != "avoid":
            state = "avoid"
            if left_value > right_value:
                avoid_direction = -1
            else:
                avoid_direction = 1
        avoid_end = time + AVOID_TIME
    elif state == "avoid" and time < avoid_end:
        pass
    elif red_width > 0:
        state = "approach"
    elif state != "search":
        # After an obstacle: turn to look around. Goal lost: drive forward first
        if state == "avoid":
            turn_target = FULL_TURN
        else:
            turn_target = 0.0
        state = "search"
        turn_start = right_position
        forward_end = time + FORWARD_TIME

    # Wheel speeds for each state
    if state == "search":
        if right_position - turn_start < turn_target:
            left_speed = -TURN_SPEED
            right_speed = TURN_SPEED
            forward_end = time + FORWARD_TIME
        else:
            left_speed = FORWARD_SPEED
            right_speed = FORWARD_SPEED
            if time > forward_end:
                turn_start = right_position
                turn_target = random.uniform(0.5 * FULL_TURN, 1.5 * FULL_TURN)

    elif state == "approach":
        # Proportional control: keep the red area in the center of the image
        error = (width / 2 - red_center) / (width / 2)
        left_speed = FORWARD_SPEED - KP * error
        right_speed = FORWARD_SPEED + KP * error

    elif state == "avoid":
        if obstacle:
            left_speed = -avoid_direction * TURN_SPEED
            right_speed = avoid_direction * TURN_SPEED
        else:
            left_speed = FORWARD_SPEED
            right_speed = FORWARD_SPEED

    elif state == "escape":
        left_speed = -FORWARD_SPEED
        right_speed = -0.5 * FORWARD_SPEED

    else:   # arrived
        left_speed = 0.0
        right_speed = 0.0

    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

    # LEDs: orange = searching, orange + green = approaching, green = arrived
    orange_led.set(int(state != "arrived"))
    green_led.set(int(state == "approach" or state == "arrived"))
