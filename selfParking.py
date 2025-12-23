from irobot_edu_sdk.backend.bluetooth import Bluetooth
from irobot_edu_sdk.robots import event, hand_over, Color, Robot, Root, Create3
from irobot_edu_sdk.music import Note

import math as m

# robot is the instance of the robot that will allow us to call its methods and to define events with the @event decorator.
robot = Create3(Bluetooth("MATIAS-BOT"))  # Will connect to the first robot found.

HAS_COLLIDED = False
SENSOR2CHECK = 0
ARRIVAL_THRESHOLD = 5

# Implementation for fail-safe robots
# EITHER BUTTON
@event(robot.when_touched, [True, True])  # User buttons: [(.), (..)]
async def when_either_button_touched(robot):
    global HAS_COLLIDED
    HAS_COLLIDED = True
    await robot.set_lights_rgb(255, 0, 0)
    await robot.stop()

# EITHER BUMPER
@event(robot.when_bumped, [True, True])  # [left, right]
async def when_either_bumped(robot):
    global HAS_COLLIDED
    HAS_COLLIDED = True
    await robot.set_lights_rgb(255, 0, 0)
    await robot.stop()

# ==========================================================

# Helper Functions

# === FIND WHICH SIDE THE WALLS ARE COMING FROM
async def findWall(robot):
    global SENSOR2CHECK
    await robot.set_wheel_speeds(10, 10)
    start = await robot.get_position()
    while True:
        prox = (await robot.get_ir_proximity()).sensors
        right = [prox[4], prox[5], prox[6]]
        left = [prox[1], prox[2], prox[3]]
        right_dist = (4095 / max(right) + 1)
        left_dist = (4095 / max(left) + 1)
        if (60 >= left_dist >= 30) or (60 >= right_dist >= 30):
            await robot.stop()
            if left_dist < right_dist:
                SENSOR2CHECK = 0
            else:
                SENSOR2CHECK = 6


# === MOVE UNTIL WE FIND A GAP, TRACK LARGEST
async def findGaps(robot):
    global SENSOR2CHECK
    gaps = []
    await robot.set_wheel_speeds(10, 10)
    while True:
        prox = (await robot.get_ir_proximity()).sensors
        front = [prox[3]]
        front_dist = 4095 / (max(front) + 1)
        side_dist = 4095 / (prox[SENSOR2CHECK] + 1)
        if front_dist < 10:
            await robot.stop()
            break
        if side_dist > 30:
            await robot.stop()
            gap = await calculateGap(robot)
            if gap is not None and len(gap) == 2:
                (x1, y1), (x2, y2) = gap
                gap_length = m.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
                gaps.append((gap, gap_length))
        await robot.set_wheel_speeds(10, 10)
    if gaps:
        largest_gap = max(gaps, key = lambda g: g[1])[0]
        return largest_gap
    else:
        return (0, 0)

# === MOVE ALONG A FOUND GAP TO GET ITS START AND END
async def calculateGap(robot):
    threshold = 30
    x1, x2 = await robot.get_position()
    while True:
        side_dist = await robot.get_ir_proximity(SENSOR2CHECK)
        if side_dist > threshold:
            await robot.move(5)
        else:
            x2, y2 = await robot.get_position()
            return ((x1, y1), (x2, y2))
        

# === ADJUST COURSE TO ENSURE MOVING IN A STRAIGHT LINE
def angleToDest(current, dest):
    (x1, y1), (x2, y2) = current, dest
    cx, cy = x2 - x1, y2 - y1
    angle = m.degrees(m.atan2(cy, cx))
    return angle

async def courseCorrect(robot):
    position = await robot.get_position()
    x, y = position.x, position.y
    error = angleToDest((x, y), (0, 0))
    if abs(error) > 0:
        await robot.turn_left(3)
    else:
        await robot.turn_right(3)


# === MOVE FROM THE END OF THE COURSE TO THE LARGEST GAP
async def park(robot, largest_gap):
    global SENSOR2CHECK
    gap_pos = await findGaps(robot)
    if gap_pos == (0, 0):
        return
    (sx, sy), (ex, ey) = gap_pos
    cx = (sx + ex) / 2
    cy = (xy + ey) / 2
    await robot.navigate_to(cx, cy)
    if SENSOR2CHECK == 0:
        await robot.turn(-90)
    else:
        await robot.turn(90)
    await robot.move(50)
    await robot.set_lights_rgb(0, 255, 0)
    await robot.play_note(Note.C6, 0.5)

# ==========================================================

# Main function

@event(robot.when_play)
async def selfParking(robot):
    await robot.set_lights_spin_rgb(0, 0, 255)
    await findWall(robot)
    largest_gap = await findGaps(robot)
    success = await park(robot, largest_gap)
    if success:
        await robot.set_lights_spin_rgb(0, 255, 0)
    else:
        await robot.set_ights_spin_rgb(255, 0, 0)


# start the robot
robot.play()
