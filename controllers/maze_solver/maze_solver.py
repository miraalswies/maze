"""Maze solver for the e-puck robot in Webots (wall-following algorithm).

Idea: keep one "hand" on the wall. In a maze whose walls are all connected,
this always reaches the exit. The exit is a RED wall, recognised by the camera.
"""
from controller import Robot

# ---------------- Settings you can change ----------------
HAND = "left"          # "left" or "right": which wall to follow
SPEED = 4.0            # cruise wheel speed in rad/s (motor limit is 6.28)
WALL_DISTANCE = 0.025  # wanted gap between side sensor and wall (m)
FRONT_STOP = 0.028     # turn away when a front wall is closer than this (m)
FRONT_CLEAR = 0.050    # stop turning when the front is free up to this (m)
KP_SIDE = 60.0         # reaction to the side sensor (90 degrees)
KP_DIAG = 60.0         # reaction to the diagonal sensor (45 degrees)
TIME_LIMIT = 600       # give up after this many simulated seconds
# ---------------------------------------------------------

MAX_SPEED = 6.28
WHEEL_RADIUS = 0.02    # m
SENSOR_RANGE = 0.07    # m
DIAG_DISTANCE = (WALL_DISTANCE + 0.006) * 1.414

# Sensor reading -> distance (m), approximate e-puck response curve.
CURVE = [(67.19, 0.07), (104.09, 0.06), (120.0, 0.05), (158.03, 0.04),
         (234.93, 0.03), (383.84, 0.02), (601.46, 0.015), (1465.73, 0.01),
         (2133.33, 0.005), (4095.0, 0.0)]


def to_distance(value):
    """Convert a raw reading to metres by linear interpolation."""
    if value <= CURVE[0][0]:
        return SENSOR_RANGE
    for (v0, d0), (v1, d1) in zip(CURVE, CURVE[1:]):
        if value <= v1:
            return d0 + (d1 - d0) * (value - v0) / (v1 - v0)
    return 0.0


def sees_red(camera):
    """True when most of the middle of the image is red (the exit wall)."""
    image = camera.getImage()
    if not image:
        return False
    w, h = camera.getWidth(), camera.getHeight()
    red = total = 0
    for y in range(h // 3, 2 * h // 3, 2):
        for x in range(w // 4, 3 * w // 4, 2):
            i = 4 * (y * w + x)                      # pixels are B, G, R, A
            b, g, r = image[i], image[i + 1], image[i + 2]
            total += 1
            if r > 40 and r > 1.8 * max(g, b):
                red += 1
    return red > 0.5 * total


def clamp(v):
    return max(-MAX_SPEED, min(MAX_SPEED, v))


robot = Robot()
step = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
for motor in (left_motor, right_motor):
    motor.setPosition(float("inf"))                  # speed-control mode
    motor.setVelocity(0.0)

encoders = [robot.getDevice("left wheel sensor"),
            robot.getDevice("right wheel sensor")]
ps = [robot.getDevice(f"ps{i}") for i in range(8)]
camera = robot.getDevice("camera")
for device in encoders + ps + [camera]:
    device.enable(step)

# Front: ps0, ps7. Left side: ps5 (90 deg), ps6 (45 deg). Right: ps2, ps1.
side_id, diag_id = (5, 6) if HAND == "left" else (2, 1)
state = None
turning = False
turns = 0
travelled = 0.0
last_wheels = None
robot.step(step)                                     # first sensor values
start_time = robot.getTime()

while robot.step(step) != -1:
    elapsed = robot.getTime() - start_time

    # Odometry: distance travelled by the robot centre
    wheels = [e.getValue() for e in encoders]
    if last_wheels:
        travelled += abs(sum(wheels) - sum(last_wheels)) / 2 * WHEEL_RADIUS
    last_wheels = wheels

    # 1) SENSE
    front = min(to_distance(ps[0].getValue()), to_distance(ps[7].getValue()))
    side = to_distance(ps[side_id].getValue())
    diag = to_distance(ps[diag_id].getValue())

    # 2) DECIDE
    if front < 0.045 and sees_red(camera):
        new_state = "EXIT"
    elif elapsed > TIME_LIMIT:
        new_state = "TIMEOUT"
    elif front < FRONT_STOP or (turning and front < FRONT_CLEAR):
        new_state = "TURN_AWAY"                      # wall ahead
    elif side < 0.055:
        new_state = "FOLLOW_WALL"
    else:
        new_state = "TURN_TO_WALL"                   # opening: go around it
    turning = new_state == "TURN_AWAY"

    if new_state != state:
        state = new_state
        turns += state == "TURN_AWAY"
        print(f"[{elapsed:6.1f}s] {state}")

    # 3) ACT ("near" = wheel on the followed-wall side, "far" = the other)
    if state in ("EXIT", "TIMEOUT"):
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        print(f"Result: {state} | hand: {HAND} | time: {elapsed:.1f} s | "
              f"distance: {travelled:.2f} m | turns away: {turns}")
        break
    if state == "TURN_AWAY":
        near, far = 0.5 * SPEED, -0.5 * SPEED
    elif state == "FOLLOW_WALL":
        # Positive correction = too far from the wall, steer towards it
        correction = (KP_SIDE * (side - WALL_DISTANCE)
                      + KP_DIAG * (min(diag, DIAG_DISTANCE + 0.004) - DIAG_DISTANCE))
        correction = max(-1.5, min(1.5, correction))
        near, far = SPEED - correction, SPEED + correction
    else:
        near, far = 0.46 * SPEED, 1.1 * SPEED

    left, right = (near, far) if HAND == "left" else (far, near)
    left_motor.setVelocity(clamp(left))
    right_motor.setVelocity(clamp(right))
