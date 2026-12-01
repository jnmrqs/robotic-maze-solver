"""Maze-solving robot for LEGO SPIKE Prime (right-hand rule).

Structure:
    Geometry      cell measurements, calibrated from the walls
    Gyro          heading, corrected by the side wall
    Sensor        ultrasonic sensor mounted on a rotating motor
    DriftWindow   estimates gyro drift while driving straight
    Segment       state of one corridor between two decisions
    Robot         movements (drive, turn, follow a corridor)
    Maze          path decision and main loop
"""

from hub import light_matrix, motion_sensor, port
import distance_sensor
import motor
import motor_pair
import runloop

# --- Ports ------------------------------------------------------------
PORT_LEFT = port.B
PORT_RIGHT = port.A
PORT_SENSOR_MOTOR = port.C
PORT_DISTANCE = port.D
PAIR = motor_pair.PAIR_1

# --- Physical measurements (mm) ---------------------------------------
INNER_WIDTH = 200           # free space between two walls
WALL_THICKNESS = 5
DEFAULT_CELL = INNER_WIDTH + WALL_THICKNESS
SENSOR_RADIUS = 20          # sensor motor axis to the sensor face
SENSOR_OFFSET = 35          # sensor axis ahead of the wheel axis
WHEEL_DIAMETER = 56

# --- Ultrasonic sensor (mm) -------------------------------------------
SENSOR_MIN_RANGE = 45       # below this it returns -1 (dead zone)
FRONT_STOP = 90             # stop distance by sensor; the rest by encoder
FAR = 9999                  # no known wall ahead

# --- Control ----------------------------------------------------------
YAW_SIGN = -1               # turning right must increase the heading
LOOK_RIGHT = -90            # sensor motor degrees to look right
LOOK_LEFT = -LOOK_RIGHT
SENSOR_TURN_LIMIT = 90
CRUISE_SPEED = 220          # deg/s on straights
MIN_SPEED = 120
TURN_TOLERANCE = 15         # tenths of a degree
WALL_GAIN = 2               # tenths of a degree per mm of side error
MAX_TILT = 80               # tenths of a degree
OPENING_CONFIRM = 25        # mm an opening must persist
OPENING_ADJUST = -15        # extra mm after finding an opening
MAX_SEGMENT_CELLS = 2       # cells per segment when the front is far
DRIFT_WINDOW_MM = 80        # gyro correction window

class Turn:
    """Possible turns, in tenths of a degree."""

    RIGHT = 900
    FORWARD = 0
    LEFT = -900
    U_TURN = 1800
    LETTER = {900: "R", 0: "F", -900: "L", 1800: "U"}

def clamp(value, limit):
    """Restrict value to the range [-limit, limit]."""
    return max(-limit, min(limit, value))

def mm_to_degrees(mm):
    """Wheel distance (mm) to motor degrees."""
    return mm * 36000 // (314 * WHEEL_DIAMETER)

def degrees_to_mm(degrees):
    """Motor degrees to wheel distance (mm)."""
    return degrees * 314 * WHEEL_DIAMETER // 36000

def is_open(distance, limit):
    """True if the reading means an opening (no echo or beyond limit)."""
    return distance < 0 or distance > limit

class Geometry:
    """Distances derived from the cell size, calibrated by two walls."""

    def __init__(self):
        self.calibrated = False
        self.set((DEFAULT_CELL - WALL_THICKNESS) // 2 - SENSOR_RADIUS,
                 DEFAULT_CELL)

    def set(self, side, cell):
        self.side = side
        self.cell = cell
        self.wall = side + cell // 2
        self.center = side - SENSOR_OFFSET
        self.front_wall = self.center + cell // 2
        self.exit = side + cell * 3

    def try_calibrate(self, right, left):
        """Calibrate if both readings are the neighbouring walls.

        gap = right + left + 2 * radius, with a plausible radius.
        """
        if self.calibrated or right < 0 or left < 0:
            return
        radius = (INNER_WIDTH - right - left) // 2
        if -10 <= radius <= 80:
            self.set((right + left) // 2, DEFAULT_CELL)
            self.calibrated = True

class Gyro:
    """Heading in tenths of a degree, drift corrected by the wall."""

    def __init__(self):
        self.offset = 0

    @staticmethod
    def zero():
        motion_sensor.reset_yaw(0)

    def heading(self):
        yaw = motion_sensor.tilt_angles()[0]
        return yaw * YAW_SIGN + self.offset

    def error(self, target):
        """Shortest difference (-1800..1800) to the target heading."""
        d = (target - self.heading()) % 3600
        return d - 3600 if d >= 1800 else d

    def correct(self, target, d1, d2, travelled):
        """Correct the offset using the right wall.

        After driving `travelled` mm the wall distance went from d1 to
        d2: psi = -573 * (d2 - d1) / travelled (tenths of a degree).
        """
        delta = d2 - d1
        if abs(delta) > 25 or travelled < 40:
            return
        wall_angle = -573 * delta // travelled
        if abs(wall_angle) > 150:
            return
        adjustment = (wall_angle + self.error(target)) // 2
        self.offset += clamp(adjustment, 30)

class Sensor:
    """Ultrasonic sensor on the rotating motor."""

    @staticmethod
    def read():
        return distance_sensor.distance(PORT_DISTANCE)

    async def look(self, position):
        """Median of 5 readings at position; -1 if there is no echo."""
        position = clamp(position, SENSOR_TURN_LIMIT)
        await motor.run_to_relative_position(
            PORT_SENSOR_MOTOR, position, 500)
        await runloop.sleep_ms(120)
        valid = []
        for _ in range(5):
            d = self.read()
            if d >= 0:
                valid.append(d)
            await runloop.sleep_ms(25)
        if len(valid) < 2:
            return -1
        valid.sort()
        return valid[len(valid) // 2]

    async def look_side(self, position):
        """Look sideways; with no echo, retry at 80 degrees (not closer)."""
        d = await self.look(position)
        if d < 0:
            d = await self.look(position * 8 // 9)
        return d


class DriftWindow:
    """Measures the wall distance at two points of a straight."""

    SAMPLES = 5

    def __init__(self):
        self.size = mm_to_degrees(DRIFT_WINDOW_MM)
        self.start = -1
        self.distance = 0
        self.readings = []

    def reset(self):
        self.start = -1
        self.readings = []

    def add(self, d, position, target, gyro):
        self.readings.append(d)
        if len(self.readings) > self.SAMPLES:
            self.readings.pop(0)
        if len(self.readings) < self.SAMPLES:
            return
        average = sum(self.readings) // self.SAMPLES
        if self.start < 0:
            self.start, self.distance = position, average
        elif position - self.start >= self.size:
            gyro.correct(target, self.distance, average,
                         degrees_to_mm(position - self.start))
            self.start, self.distance = position, average


class Segment:
    """State of a corridor up to the next decision."""

    def __init__(self, geometry, front, armed, entering):
        self.geometry = geometry
        self.armed = armed
        self.entering = entering
        self.base = FAR
        if front < 0:
            self.stop = mm_to_degrees(geometry.cell)
            self.reason = "limit"
        elif front > geometry.exit:
            self.stop = mm_to_degrees(geometry.cell * MAX_SEGMENT_CELLS)
            self.reason = "limit"
        else:
            self.stop = mm_to_degrees(front - FRONT_STOP)
            self.reason = "wall"
            self.base = front
        self.confirm = mm_to_degrees(OPENING_CONFIRM)
        self.one_cell = mm_to_degrees(geometry.cell)
        self.to_center = mm_to_degrees(
            SENSOR_OFFSET + (geometry.cell - WALL_THICKNESS) // 2
            + OPENING_ADJUST)
        self.start = -1
        self.last = geometry.side
        self.window = DriftWindow()

    def remaining(self, position):
        """Estimated front distance after driving `position` degrees."""
        if self.base == FAR:
            return FAR
        return self.base - degrees_to_mm(position)

    def update(self, d, position, target, gyro):
        """React to the side reading d at the given position.

        Returns the wanted tilt, or None when the segment is over.
        """
        if d >= 0:
            self.last = d
        if self.reason == "opening":
            return 0
        # -1 right after a short reading = dead zone, not an opening
        close = ((0 <= d < SENSOR_MIN_RANGE + 10)
                 or (d < 0 and self.last < SENSOR_MIN_RANGE + 20))
        if close:
            self.armed = True
            self.start = -1
            return -MAX_TILT
        if 0 <= d < self.geometry.wall:
            self.armed = True
            self.start = -1
            self.window.add(d, position, target, gyro)
            side_error = d - self.geometry.side
            return clamp(side_error * WALL_GAIN, MAX_TILT)
        if self.armed:
            self.window.reset()
            self._find_opening(position)
            return 0
        if not self.entering and position >= self.one_cell:
            self.reason = "no_wall"
            return None
        return 0

    def _find_opening(self, position):
        if self.start < 0:
            self.start = position
        elif position - self.start >= self.confirm:
            self.reason = "opening"
            self.stop = min(self.stop, self.start + self.to_center)

class Robot:
    """Robot movements."""

    def __init__(self):
        motor_pair.pair(PAIR, PORT_LEFT, PORT_RIGHT)
        self.geometry = Geometry()
        self.gyro = Gyro()
        self.sensor = Sensor()

    async def start(self):
        """Zero the references (robot standing still) and calibrate."""
        motor.reset_relative_position(PORT_SENSOR_MOTOR, 0)
        await runloop.sleep_ms(2500)
        self.gyro.zero()
        self.geometry.try_calibrate(
            await self.sensor.look_side(LOOK_RIGHT),
            await self.sensor.look_side(LOOK_LEFT))
        await self.sensor.look(0)

    @staticmethod
    def drive(left, right):
        motor_pair.move_tank(PAIR, int(left), int(right))

    @staticmethod
    def stop():
        motor_pair.stop(PAIR)

    async def brake(self, wait=100):
        self.stop()
        await runloop.sleep_ms(wait)

    def _steering(self, target, limit):
        return clamp(self.gyro.error(target) * 2, limit)

    async def move_mm(self, target, mm):
        """Drive mm by encoder (negative = reverse), holding the heading."""
        degrees = mm_to_degrees(abs(mm))
        speed = 150 if mm > 0 else -150
        motor.reset_relative_position(PORT_LEFT, 0)
        while abs(motor.relative_position(PORT_LEFT)) < degrees:
            c = self._steering(target, 80)
            self.drive(speed + c, speed - c)
            await runloop.sleep_ms(10)
        await self.brake()

    async def turn_to(self, target):
        """Spin in place to the target heading (up to 3 attempts)."""
        for _ in range(3):
            while abs(self.gyro.error(target)) > TURN_TOLERANCE:
                e = self.gyro.error(target)
                speed = max(80, min(300, abs(e) // 2))
                direction = 1 if e > 0 else -1
                self.drive(direction * speed, -direction * speed)
                await runloop.sleep_ms(5)
            await self.brake(150)
            if abs(self.gyro.error(target)) <= TURN_TOLERANCE:
                return

    @staticmethod
    def _approach_speed(d):
        """Speed to reach FRONT_STOP; None once there."""
        if d < 0:
            return -80
        e = d - FRONT_STOP
        if abs(e) <= 4:
            return None
        speed = clamp(e * 4, 150)
        if abs(speed) < 60:
            speed = 60 if speed > 0 else -60
        return speed

    async def approach_front(self, target, remaining):
        """Go to the centre of a cell that has a wall ahead."""
        await self.sensor.look(0)
        if remaining < FRONT_STOP:
            await self.move_mm(target, remaining - FRONT_STOP)
        for _ in range(200):
            speed = self._approach_speed(self.sensor.read())
            if speed is None:
                break
            c = self._steering(target, 80)
            self.drive(speed + c, speed - c)
            await runloop.sleep_ms(10)
        await self.brake()
        await self.move_mm(target, FRONT_STOP - self.geometry.center)

    async def follow(self, target, armed, entering):
        """Follow a corridor with the sensor looking right.

        Returns (reason, armed, remaining); remaining is the estimated
        front distance.
        """
        front = await self.sensor.look(0)
        if front < 0:
            front = await self.sensor.look(0)
        if 0 <= front <= self.geometry.front_wall:
            return "wall", armed, front

        segment = Segment(self.geometry, front, armed, entering)
        await self.sensor.look(LOOK_RIGHT)
        motor.reset_relative_position(PORT_LEFT, 0)
        position = 0
        while True:
            position = abs(motor.relative_position(PORT_LEFT))
            if position >= segment.stop:
                break
            tilt = segment.update(
                self.sensor.read(), position, target, self.gyro)
            if tilt is None:
                break
            speed = max(MIN_SPEED, min(
                CRUISE_SPEED, MIN_SPEED + position * 3,
                MIN_SPEED + (segment.stop - position) * 3))
            c = self._steering(target + tilt, 150)
            self.drive(speed + c, speed - c)
            await runloop.sleep_ms(10)
        await self.brake()
        return segment.reason, segment.armed, segment.remaining(position)

class Maze:
    """Chooses the path with the right-hand rule."""

    def __init__(self, robot):
        self.robot = robot
        self.log = []

    async def _observe(self, target, remaining):
        """Stop at the decision point and read front, right and left."""
        robot = self.robot
        measured = await robot.sensor.look(0)
        if measured >= 0:
            remaining = measured
        wall_ahead = remaining <= robot.geometry.front_wall
        if wall_ahead:
            await robot.approach_front(target, remaining)
        right = await robot.sensor.look_side(LOOK_RIGHT)
        left = await robot.sensor.look_side(LOOK_LEFT)
        await robot.sensor.look(0)
        robot.geometry.try_calibrate(right, left)
        return wall_ahead, remaining, right, left

    async def _choose_turn(self, wall_ahead, right, left):
        wall = self.robot.geometry.wall
        if is_open(right, wall):
            return Turn.RIGHT
        if not wall_ahead:
            return Turn.FORWARD
        if is_open(left, wall):
            return Turn.LEFT
        # A U-turn is a strong decision: confirm both sides first
        sensor = self.robot.sensor
        right = await sensor.look(LOOK_RIGHT)
        left = await sensor.look(LOOK_LEFT)
        await sensor.look(0)
        if is_open(right, wall):
            return Turn.RIGHT
        if is_open(left, wall):
            return Turn.LEFT
        return Turn.U_TURN

    def _is_outside(self, wall_ahead, remaining, right, left):
        exit_distance = self.robot.geometry.exit
        return (not wall_ahead and remaining > exit_distance
                and is_open(right, exit_distance)
                and is_open(left, exit_distance))

    async def solve(self):
        robot = self.robot
        await robot.start()
        target = 0
        armed = False
        entering = True     # on the 1st decision do not turn just because
        outside = 0         # the right side is open
        while True:
            reason, armed, remaining = await robot.follow(
                target, armed, entering)
            if reason == "limit":
                continue
            entering = False

            wall_ahead, remaining, right, left = (
                await self._observe(target, remaining))
            if self._is_outside(wall_ahead, remaining, right, left):
                outside += 1
                if outside >= 2:
                    break
            else:
                outside = 0

            turn = await self._choose_turn(wall_ahead, right, left)
            self._record(turn, reason, wall_ahead, remaining, right, left)
            if turn == Turn.FORWARD:
                armed = True
                continue
            target = (target + turn) % 3600
            await robot.turn_to(target)
            armed = False
        await self._finish()

    def _record(self, turn, reason, wall_ahead, remaining, right, left):
        letter = Turn.LETTER[turn]
        light_matrix.write(letter)
        self.log.append((
            len(self.log) + 1, letter, reason,
            "WALL" if wall_ahead else remaining,
            right, left, self.robot.gyro.offset))

    async def _finish(self):
        self.robot.stop()
        await self.robot.sensor.look(0)
        print("n, turn, reason, front, right, left, gyro_offset")
        for row in self.log:
            print(row)

async def main():
    await Maze(Robot()).solve()

runloop.run(main())