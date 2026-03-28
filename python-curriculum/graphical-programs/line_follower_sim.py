"""
Line-Following Robot Simulator
================================
An educational simulator that teaches line-following algorithms used in robotics.

The robot API (ColorSensor, MotorPair) mirrors the real Lego Spike Prime Python API,
so code you write here transfers directly to a physical robot.

HOW TO RUN:
    python line_follower_sim.py

HOW TO LEARN:
    1. Watch each algorithm and see how the robot behaves differently
    2. Adjust the Kp / Kd sliders and observe what happens
    3. Try writing your own algorithm — copy an existing one as a starting point
    4. The "Code" panel shows the exact Python each algorithm uses

ADDING YOUR OWN ALGORITHM:
    1. Create a class that inherits from Algorithm (see examples below)
    2. Implement the step() method — call motor_pair.move() inside it
    3. Add your class to the ALGORITHM_REGISTRY list at the bottom of this file
"""

import tkinter as tk
from tkinter import font as tkfont
import math

# ── Configuration ─────────────────────────────────────────────────────────────
CANVAS_W     = 820       # simulation canvas width  (pixels)
CANVAS_H     = 540       # simulation canvas height (pixels)
LINE_WIDTH   = 20        # width of the black line  (pixels)
SENSOR_OFFSET = 22       # how far ahead of center the sensor sits (pixels)
ROBOT_W      = 30        # robot body width  (pixels)
ROBOT_H      = 44        # robot body length (pixels)
WHEEL_BASE   = 28        # pixel distance between wheels (affects turn radius)
TICK_MS      = 33        # milliseconds per frame (~30 fps)
BASE_SPEED   = 28        # default forward speed passed to algorithms

# Colors
FLOOR_GRAY    = 240      # near-white floor (0-255 grayscale)
LINE_GRAY     = 20       # near-black line  (0-255 grayscale)
ROBOT_COLOR   = "#2255CC"
SENSOR_COLOR_ON_LINE  = "#FF4444"   # red   = sensor sees line
SENSOR_COLOR_OFF_LINE = "#44DD44"   # green = sensor sees floor


# ── Floor map ─────────────────────────────────────────────────────────────────
# The floor is stored as a flat bytearray of grayscale values (0=black, 255=white).
# This lets sensor reads be simple array lookups — fast and easy to understand.

def _paint_disk(floor_map, cx, cy, radius, color):
    """Paint a filled circle into the floor_map bytearray."""
    r2 = radius * radius
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy <= r2:
                px, py = cx + dx, cy + dy
                if 0 <= px < CANVAS_W and 0 <= py < CANVAS_H:
                    floor_map[py * CANVAS_W + px] = color


def build_floor_ellipse():
    """
    Build an oval track — like a running track.
    Returns (floor_map bytearray, start_x, start_y, start_heading_degrees).
    """
    floor_map = bytearray([FLOOR_GRAY] * (CANVAS_W * CANVAS_H))
    cx, cy = CANVAS_W // 2, CANVAS_H // 2
    rx, ry = 260, 160   # ellipse radii

    # Sample the ellipse perimeter and paint thick line segments
    steps = 1200
    half = LINE_WIDTH // 2
    for i in range(steps):
        t = 2 * math.pi * i / steps
        x = int(cx + rx * math.cos(t))
        y = int(cy + ry * math.sin(t))
        _paint_disk(floor_map, x, y, half, LINE_GRAY)

    # Robot starts at the top of the ellipse, heading right (0°) — tangent direction
    start_x = cx
    start_y = cy - ry
    return floor_map, float(start_x), float(start_y), 0.0


def _bezier(p0, p1, p2, p3, t):
    """Evaluate a cubic Bezier curve at parameter t (0..1)."""
    mt = 1 - t
    x = mt**3*p0[0] + 3*mt**2*t*p1[0] + 3*mt*t**2*p2[0] + t**3*p3[0]
    y = mt**3*p0[1] + 3*mt**2*t*p1[1] + 3*mt*t**2*p2[1] + t**3*p3[1]
    return x, y


def build_floor_winding():
    """
    Build a winding S-shaped closed loop with left and right turns.
    Returns (floor_map bytearray, start_x, start_y, start_heading_degrees).
    """
    floor_map = bytearray([FLOOR_GRAY] * (CANVAS_W * CANVAS_H))
    half = LINE_WIDTH // 2

    # A closed winding path composed of cubic Bezier segments.
    # Each tuple: (P0, P1, P2, P3) control points.
    # The path closes: last point connects back to first.
    segments = [
        # Bottom-left curve (sweeping right)
        ((80, 380),  (80, 200),   (200, 100),  (350, 120)),
        # Top crossing — turns right
        ((350, 120), (480, 140),  (580, 80),   (620, 200)),
        # Right side — sweeping down and left
        ((620, 200), (650, 320),  (500, 380),  (400, 320)),
        # Inner loop — turns left
        ((400, 320), (320, 270),  (250, 330),  (220, 380)),
        # Close back to start — wide left arc
        ((220, 380), (160, 400),  (80, 410),   (80, 380)),
    ]

    steps_per_seg = 600
    for seg in segments:
        for i in range(steps_per_seg):
            t = i / steps_per_seg
            x, y = _bezier(*seg, t)
            _paint_disk(floor_map, int(x), int(y), half, LINE_GRAY)

    # Robot starts near beginning of first segment, heading right (0°)
    start_x, start_y = 80.0, 380.0
    return floor_map, start_x, start_y, 0.0


# ── Lego-Compatible API ────────────────────────────────────────────────────────
# These classes mirror the real Lego Spike Prime Python API.
# On a real robot you would import these from the spike module instead.

class ColorSensor:
    """
    Simulates a Lego Spike Prime color sensor mounted on the front of the robot.

    Real Lego Spike API equivalent:
        from spike import ColorSensor
        sensor = ColorSensor('A')
        value = sensor.get_reflected_light_intensity()  # returns 0-100
    """

    def __init__(self, floor_map, robot):
        self._floor_map = floor_map
        self._robot = robot

    def _sensor_xy(self):
        """Compute the world position of the sensor (ahead of robot center)."""
        r = self._robot
        rad = math.radians(r.heading)
        sx = r.x + math.cos(rad) * SENSOR_OFFSET
        sy = r.y + math.sin(rad) * SENSOR_OFFSET
        # Clamp to canvas bounds
        sx = max(0, min(CANVAS_W - 1, sx))
        sy = max(0, min(CANVAS_H - 1, sy))
        return int(sx), int(sy)

    def get_reflected_light_intensity(self) -> int:
        """
        Returns 0-100.
        ~5  = fully on the black line
        ~95 = fully on the white floor
        ~50 = on the edge of the line  ← this is the target for line-edge following
        """
        sx, sy = self._sensor_xy()
        # Average a small 3x3 patch to simulate sensor footprint
        total, count = 0, 0
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                px = max(0, min(CANVAS_W - 1, sx + dx))
                py = max(0, min(CANVAS_H - 1, sy + dy))
                total += self._floor_map[py * CANVAS_W + px]
                count += 1
        avg = total / count
        return int(avg / 255 * 100)

    def get_color(self) -> str:
        """
        Returns 'black' or 'white'.
        Uses a threshold of 30 (not 50) so the robot must be clearly over the
        line — not just grazing the edge — to read as black. This prevents the
        robot from flickering between states while riding the line edge.
        """
        return 'black' if self.get_reflected_light_intensity() < 30 else 'white'


class MotorPair:
    """
    Simulates a Lego Spike Prime MotorPair (two motors driving left/right wheels).

    Real Lego Spike API equivalent:
        from spike import MotorPair
        motors = MotorPair('A', 'B')
        motors.move(steering, speed)        # steer and drive
        motors.move_tank(left, right)       # independent wheel control
        motors.stop()                       # stop both motors
    """

    def __init__(self):
        self.steering = 0   # -100 (full left) to +100 (full right)
        self.speed    = 0   # -100 (reverse)   to +100 (forward)

    def move(self, steering: int, speed: int):
        """
        Drive with steering.
            steering: -100 = hard left, 0 = straight, +100 = hard right
            speed:      0  = stop,     100 = full speed forward
        """
        self.steering = max(-100, min(100, int(steering)))
        self.speed    = max(-100, min(100, int(speed)))

    def move_tank(self, left_speed: int, right_speed: int):
        """
        Control left and right wheels independently.
        Equivalent to move() with computed steering value.
        """
        self.speed    = (left_speed + right_speed) // 2
        self.steering = (right_speed - left_speed) // 2

    def stop(self):
        """Stop both motors."""
        self.steering = 0
        self.speed    = 0


# ── Robot Physics ──────────────────────────────────────────────────────────────

class Robot:
    """
    Differential-drive robot model.
    Converts MotorPair commands into 2D movement using the same mixing formula
    as a real Lego Spike Prime robot.
    """

    def __init__(self, x: float, y: float, heading: float):
        self.x       = x        # canvas X position (pixels)
        self.y       = y        # canvas Y position (pixels)
        self.heading = heading  # degrees; 0=right, 90=down (screen coords)
        self.laps    = 0        # completed laps
        self.lost    = False    # True if robot left the canvas

    def update(self, motor_pair: MotorPair, dt: float):
        """
        Advance the robot's position by dt seconds based on current motor commands.
        Uses the same steering-mix math as the Lego Spike Prime firmware.
        """
        s = motor_pair.speed
        t = motor_pair.steering

        # Differential drive wheel speeds
        left_power  = s - t * 0.5
        right_power = s + t * 0.5

        # Linear velocity (forward/backward) and angular velocity (turn rate)
        linear  = (left_power + right_power) * 0.5 * 2.2    # scale to pixels/sec
        angular = (right_power - left_power) / WHEEL_BASE * 2.2  # radians/sec

        rad = math.radians(self.heading)
        self.x       += math.cos(rad) * linear * dt
        self.y       += math.sin(rad) * linear * dt
        self.heading  = (self.heading + math.degrees(angular) * dt) % 360

        # Detect if robot has wandered off canvas
        self.lost = not (0 <= self.x < CANVAS_W and 0 <= self.y < CANVAS_H)


# ── Algorithms ────────────────────────────────────────────────────────────────
# Each algorithm is a self-contained class.
# To write your own, copy one of these and change the step() method.

class Algorithm:
    """
    Base class for all line-following algorithms.

    Your algorithm's step() method is called once per simulation frame.
    Inside step(), read the sensor and command the motors.
    Return a dict of values you want displayed in the HUD (optional).
    """
    NAME        = "Base Algorithm"
    DESCRIPTION = "Base class — do not use directly."
    CONCEPT     = ""

    def __init__(self):
        # params: shown as sliders in the UI.
        # Format: { 'param_name': {'value': default, 'min': lo, 'max': hi, 'step': increment} }
        self.params = {}

    def reset(self):
        """Called when the algorithm is selected or the sim resets. Override if needed."""
        pass

    def step(self, color_sensor: ColorSensor, motor_pair: MotorPair) -> dict:
        """
        Override this method with your control logic.
        Must call motor_pair.move() or motor_pair.move_tank().
        Return a dict of debug values for the HUD display.
        """
        raise NotImplementedError


class BangBangAlgorithm(Algorithm):
    """
    The simplest possible algorithm: if you see black, turn one way;
    if you see white, turn the other. Like flipping a light switch on and off.

    This works but causes the robot to zigzag (oscillate) along the line.
    Watch how it wobbles — that's the core problem Bang-Bang control can't solve.
    """
    NAME        = "Bang-Bang (On/Off)"
    DESCRIPTION = "Simplest control: turn hard left or hard right based on color."
    CONCEPT     = "Binary/threshold control — teaches why smooth correction matters."

    def __init__(self):
        super().__init__()
        self.params = {
            'Turn Power': {'value': 50, 'min': 10, 'max': 100, 'step': 5},
            'Speed':      {'value': BASE_SPEED, 'min': 5, 'max': 60, 'step': 5},
        }

    def step(self, color_sensor, motor_pair):
        turn  = self.params['Turn Power']['value']
        speed = self.params['Speed']['value']
        color = color_sensor.get_color()
        if color == 'black':
            motor_pair.move(-turn, speed)   # on the line → steer left to find the edge
        else:
            motor_pair.move(turn, speed)    # off the line → steer right to find it
        return {'color': color, 'steering': -turn if color == 'black' else turn}


class ProportionalAlgorithm(Algorithm):
    """
    Proportional (P) control: the further the sensor is from the target value,
    the harder the robot steers back. Like a rubber band — bigger stretch, bigger pull.

    Target is the edge of the line (~50 on the 0-100 light scale).
    Error = (sensor reading) - 50
    Steering = Kp × Error

    Increase Kp to steer more aggressively. Too high → oscillation.
    Decrease Kp → sluggish response, robot drifts wide on curves.
    """
    NAME        = "Proportional (P Control)"
    DESCRIPTION = "Steer proportionally to how far off the line edge you are."
    CONCEPT     = "Proportional control — the foundation of PID."

    def __init__(self):
        super().__init__()
        self.params = {
            'Kp':    {'value': 0.8, 'min': 0.1, 'max': 3.0, 'step': 0.1},
            'Speed': {'value': BASE_SPEED, 'min': 5, 'max': 60, 'step': 5},
        }

    def step(self, color_sensor, motor_pair):
        Kp    = self.params['Kp']['value']
        speed = self.params['Speed']['value']
        light = color_sensor.get_reflected_light_intensity()
        error    = light - 50    # positive = too far right, negative = too far left
        steering = Kp * error
        steering = max(-100, min(100, steering))
        motor_pair.move(steering, speed)
        return {'light': light, 'error': round(error, 1), 'steering': round(steering, 1)}


class PDAlgorithm(Algorithm):
    """
    PD (Proportional + Derivative) control adds a "derivative" term that looks at
    how quickly the error is changing. If the error is shrinking fast, back off the
    correction — this prevents overshooting and oscillating.

    Steering = Kp × Error + Kd × (Error - LastError)

    The Kd term is like the shock absorber on a car suspension.
    Try setting Kd=0 to see just the P term, then gradually increase it.
    """
    NAME        = "PD Control"
    DESCRIPTION = "Adds a derivative term to dampen oscillation."
    CONCEPT     = "PD control — introduces the 'D' in PID."

    def __init__(self):
        super().__init__()
        self.params = {
            'Kp':    {'value': 0.9, 'min': 0.1, 'max': 3.0,  'step': 0.1},
            'Kd':    {'value': 0.4, 'min': 0.0, 'max': 2.0,  'step': 0.05},
            'Speed': {'value': BASE_SPEED, 'min': 5, 'max': 60, 'step': 5},
        }
        self._last_error = 0.0

    def reset(self):
        self._last_error = 0.0

    def step(self, color_sensor, motor_pair):
        Kp    = self.params['Kp']['value']
        Kd    = self.params['Kd']['value']
        speed = self.params['Speed']['value']
        light      = color_sensor.get_reflected_light_intensity()
        error      = light - 50
        derivative = error - self._last_error
        steering   = Kp * error + Kd * derivative
        steering   = max(-100, min(100, steering))
        self._last_error = error
        motor_pair.move(steering, speed)
        return {
            'light':      light,
            'error':      round(error, 1),
            'derivative': round(derivative, 1),
            'steering':   round(steering, 1),
        }


class CenterFollowAlgorithm(Algorithm):
    """
    Instead of following the edge of the line, this algorithm tries to stay
    in the CENTER of the line. It samples two points — one slightly left and
    one slightly right of the sensor — and steers toward whichever side is darker.

    This is closer to how professional line-following robots work.
    It requires two virtual sensor readings per tick.
    """
    NAME        = "Center-Follow (Dual Sample)"
    DESCRIPTION = "Uses two offset samples to find and follow the line center."
    CONCEPT     = "Multi-sensor fusion and center-seeking control."

    def __init__(self):
        super().__init__()
        self.params = {
            'Kp':     {'value': 1.0, 'min': 0.1, 'max': 3.0, 'step': 0.1},
            'Offset': {'value': 10,  'min': 2,   'max': 20,  'step': 1},
            'Speed':  {'value': BASE_SPEED, 'min': 5, 'max': 60, 'step': 5},
        }

    def step(self, color_sensor, motor_pair):
        Kp     = self.params['Kp']['value']
        offset = int(self.params['Offset']['value'])
        speed  = self.params['Speed']['value']

        # Read two lateral points around the sensor position
        r   = color_sensor._robot
        rad = math.radians(r.heading)

        # Perpendicular direction (90° from heading)
        perp_x = -math.sin(rad)
        perp_y =  math.cos(rad)

        # Base sensor position
        sx, sy = color_sensor._sensor_xy()

        # Left sample
        lx = max(0, min(CANVAS_W - 1, int(sx + perp_x * offset)))
        ly = max(0, min(CANVAS_H - 1, int(sy + perp_y * offset)))
        left_val = color_sensor._floor_map[ly * CANVAS_W + lx] / 255 * 100

        # Right sample
        rx2 = max(0, min(CANVAS_W - 1, int(sx - perp_x * offset)))
        ry2 = max(0, min(CANVAS_H - 1, int(sy - perp_y * offset)))
        right_val = color_sensor._floor_map[ry2 * CANVAS_W + rx2] / 255 * 100

        # Error: difference between left and right (both should be equal if centered)
        error    = right_val - left_val   # positive = more line on right → steer right
        steering = Kp * error
        steering = max(-100, min(100, steering))
        motor_pair.move(steering, speed)
        return {
            'left':     round(left_val, 1),
            'right':    round(right_val, 1),
            'error':    round(error, 1),
            'steering': round(steering, 1),
        }


class BracketSearchAlgorithm(Algorithm):
    """
    Bracket Search: a state-machine algorithm that handles complete line loss.

    Instead of continuously tracking the line edge, this robot drives forward
    until it loses the line entirely, then uses timed turns to bracket and
    re-find it.

    States:
      FORWARD     — driving straight on black
      SEARCHING   — stopped, turning right (then left, then right...) looking for black
      RECENTERING — found black; turning back opposite for T/2 to re-center
      VERIFY      — moved forward one tick; check we're still on black

    When the search window expires without finding black, the direction flips and
    the window grows by the Growth Factor (linear growth, e.g. 200 → 300 → 450ms).
    The robot always starts searching RIGHT.
    """
    NAME        = "Bracket Search"
    DESCRIPTION = "Stop, search right/left with growing windows, re-center by T/2."
    CONCEPT     = "State machine with timed search and proportional re-centering."

    # State constants
    FORWARD     = "forward"
    SEARCHING   = "searching"
    RECENTERING = "recentering"
    VERIFY      = "verify"

    def __init__(self):
        super().__init__()
        self.params = {
            'Speed':          {'value': 28,  'min': 5,   'max': 60,  'step': 5},
            'Turn Power':     {'value': 30,  'min': 10,  'max': 100, 'step': 5},
            'Init Window ms': {'value': 200, 'min': 50,  'max': 600, 'step': 25},
            'Growth Factor':  {'value': 1.5, 'min': 1.1, 'max': 3.0, 'step': 0.1},
        }

    # How many consecutive white frames must occur before we declare the line lost.
    # This prevents a single edge-grazing pixel from triggering a full stop.
    WHITE_FRAMES_THRESHOLD = 4

    def reset(self):
        self._state        = self.FORWARD
        self._search_dir   = 1      # +1 = right, -1 = left; always start right
        self._window_ms    = 0.0    # current search window duration (ms)
        self._elapsed_ms   = 0.0    # time spent turning in current search leg
        self._turn_time_ms = 0.0    # recorded time to find black (used for T/2)
        self._recenter_ms  = 0.0    # time spent in RECENTERING so far
        self._white_count  = 0      # consecutive white frames seen while FORWARD

    def step(self, color_sensor, motor_pair):
        black   = color_sensor.get_color() == 'black'
        speed   = self.params['Speed']['value']
        turn    = self.params['Turn Power']['value']
        init_w  = self.params['Init Window ms']['value']
        growth  = self.params['Growth Factor']['value']
        dt_ms   = TICK_MS   # milliseconds per simulation tick

        # ── FORWARD ───────────────────────────────────────────────────────────
        if self._state == self.FORWARD:
            if black:
                self._white_count = 0              # reset edge-noise counter
                motor_pair.move(0, speed)          # straight ahead
            else:
                self._white_count += 1
                motor_pair.move(0, speed)          # keep moving while counting
                if self._white_count >= self.WHITE_FRAMES_THRESHOLD:
                    # Confirmed line loss — stop, then start searching right
                    motor_pair.stop()
                    self._state      = self.SEARCHING
                    self._search_dir = 1           # always start right
                    self._window_ms  = init_w
                    self._elapsed_ms = 0.0
                    self._white_count = 0

        # ── SEARCHING ─────────────────────────────────────────────────────────
        elif self._state == self.SEARCHING:
            self._elapsed_ms += dt_ms
            if black:
                # Found the line — record how long it took, switch to recentering
                self._turn_time_ms = self._elapsed_ms
                self._recenter_ms  = 0.0
                self._state        = self.RECENTERING
                # Immediately command opposite turn for recentering
                motor_pair.move(-int(turn * self._search_dir), speed // 2)
            elif self._elapsed_ms >= self._window_ms:
                # Search window expired — flip direction, grow window, reset timer
                self._search_dir *= -1
                self._window_ms  *= growth
                self._elapsed_ms  = 0.0
                motor_pair.move(int(turn * self._search_dir), 0)  # turn in place
            else:
                motor_pair.move(int(turn * self._search_dir), 0)  # turn in place

        # ── RECENTERING ───────────────────────────────────────────────────────
        elif self._state == self.RECENTERING:
            self._recenter_ms += dt_ms
            if self._recenter_ms >= self._turn_time_ms / 2:
                # Done recentering — move forward and verify
                self._state = self.VERIFY
                motor_pair.move(0, speed)
            else:
                motor_pair.move(-int(turn * self._search_dir), speed // 2)

        # ── VERIFY ────────────────────────────────────────────────────────────
        elif self._state == self.VERIFY:
            if black:
                # Successfully recentered — resume forward
                self._state = self.FORWARD
                motor_pair.move(0, speed)
            else:
                # Timing was off — restart search from current direction
                self._state      = self.SEARCHING
                self._window_ms  = init_w
                self._elapsed_ms = 0.0
                motor_pair.move(int(turn * self._search_dir), 0)

        return {
            'state':      self._state,
            'dir':        'R' if self._search_dir > 0 else 'L',
            'white_ct':   self._white_count,
            'elapsed':    f"{self._elapsed_ms:.0f}ms",
            'window':     f"{self._window_ms:.0f}ms",
        }


# ── Algorithm Registry ─────────────────────────────────────────────────────────
# Add your own algorithm class here to make it appear in the UI.
ALGORITHM_REGISTRY = [
    BracketSearchAlgorithm,
    BangBangAlgorithm,
    ProportionalAlgorithm,
    PDAlgorithm,
    CenterFollowAlgorithm,
]


# ── Floor image helper ─────────────────────────────────────────────────────────

def floor_map_to_photoimage(floor_map: bytearray) -> tk.PhotoImage:
    """Convert a grayscale bytearray to a tkinter PhotoImage (no PIL needed).
    Uses a pre-built lookup table and PhotoImage.put() row-by-row for speed."""
    # Pre-build all 256 possible hex color strings once
    _hex = [f"#{v:02x}{v:02x}{v:02x}" for v in range(256)]

    img = tk.PhotoImage(width=CANVAS_W, height=CANVAS_H)
    for y in range(CANVAS_H):
        offset = y * CANVAS_W
        row_data = "{" + " ".join(_hex[v] for v in floor_map[offset:offset + CANVAS_W]) + "}"
        img.put(row_data, to=(0, y))
    return img


# ── Main Application ───────────────────────────────────────────────────────────

class App:
    """Main application: builds the UI and runs the simulation loop."""

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Line-Following Robot Simulator")
        self.root.resizable(False, False)

        # State
        self._running     = False
        self._path_type   = tk.StringVar(value="ellipse")
        self._algo_index  = tk.IntVar(value=0)
        self._algorithm   = None
        self._param_vars  = {}   # param_name → tk.DoubleVar
        self._param_widgets = [] # list of widgets to destroy on algo change

        # Simulation objects (initialized in _reset)
        self._floor_map  = None
        self._robot      = None
        self._motor_pair = MotorPair()
        self._sensor     = None
        self._floor_img  = None   # static PhotoImage of the floor
        self._robot_poly = None   # canvas polygon item id
        self._sensor_dot = None   # canvas oval item id

        self._build_ui()
        self._reset()

    # ── UI Construction ────────────────────────────────────────────────────────

    def _build_ui(self):
        mono = tkfont.Font(family="Courier", size=10)
        label_font = tkfont.Font(family="Helvetica", size=9, weight="bold")

        # ── Left: simulation canvas ────────────────────────────────────────────
        self._canvas = tk.Canvas(
            self.root, width=CANVAS_W, height=CANVAS_H,
            bg="white", cursor="crosshair"
        )
        self._canvas.grid(row=0, column=0, rowspan=2, padx=(8, 4), pady=8)

        # ── Right panel ───────────────────────────────────────────────────────
        right = tk.Frame(self.root, width=340)
        right.grid(row=0, column=1, sticky="nsew", padx=(4, 8), pady=8)
        right.grid_propagate(False)

        # Algorithm selector
        tk.Label(right, text="ALGORITHM", font=label_font).pack(anchor="w", pady=(0, 2))
        self._algo_listbox = tk.Listbox(right, height=len(ALGORITHM_REGISTRY),
                                         selectmode=tk.SINGLE, exportselection=False)
        for cls in ALGORITHM_REGISTRY:
            self._algo_listbox.insert(tk.END, cls.NAME)
        self._algo_listbox.select_set(0)
        self._algo_listbox.pack(fill="x", pady=(0, 6))
        self._algo_listbox.bind("<<ListboxSelect>>", self._on_algo_change)

        # Concept label
        self._concept_var = tk.StringVar()
        tk.Label(right, textvariable=self._concept_var, wraplength=320,
                 justify="left", fg="#555555", font=("Helvetica", 8)).pack(anchor="w", pady=(0, 6))

        # Parameters frame
        tk.Label(right, text="PARAMETERS", font=label_font).pack(anchor="w")
        self._params_frame = tk.Frame(right)
        self._params_frame.pack(fill="x", pady=(0, 6))

        # HUD / debug values
        tk.Label(right, text="SENSOR & CONTROL", font=label_font).pack(anchor="w")
        self._hud_var = tk.StringVar(value="")
        tk.Label(right, textvariable=self._hud_var, font=mono,
                 justify="left", fg="#003399", bg="#EEF3FF",
                 relief="sunken", padx=6, pady=4).pack(fill="x", pady=(0, 6))

        # Code display
        tk.Label(right, text="ALGORITHM CODE", font=label_font).pack(anchor="w")
        code_frame = tk.Frame(right)
        code_frame.pack(fill="both", expand=True, pady=(0, 4))
        scrollbar = tk.Scrollbar(code_frame)
        scrollbar.pack(side="right", fill="y")
        self._code_text = tk.Text(
            code_frame, font=("Courier", 11), wrap="none",
            yscrollcommand=scrollbar.set, height=14,
            state="disabled", bg="#1E1E1E", fg="#D4D4D4",
            insertbackground="#D4D4D4", selectbackground="#264F78"
        )
        self._code_text.pack(side="left", fill="both", expand=True)
        scrollbar.config(command=self._code_text.yview)

        # ── Bottom controls ───────────────────────────────────────────────────
        bottom = tk.Frame(self.root)
        bottom.grid(row=1, column=1, sticky="ew", padx=(4, 8), pady=(0, 8))

        tk.Button(bottom, text="▶  Start", width=8,
                  command=self._start).grid(row=0, column=0, padx=2)
        tk.Button(bottom, text="⏸  Pause", width=8,
                  command=self._pause).grid(row=0, column=1, padx=2)
        tk.Button(bottom, text="↺  Reset", width=8,
                  command=self._reset).grid(row=0, column=2, padx=2)

        tk.Label(bottom, text="  Path:").grid(row=0, column=3)
        tk.Radiobutton(bottom, text="Oval", variable=self._path_type,
                       value="ellipse", command=self._reset).grid(row=0, column=4)
        tk.Radiobutton(bottom, text="Winding", variable=self._path_type,
                       value="winding", command=self._reset).grid(row=0, column=5)

        # Status bar at bottom of canvas area
        self._status_var = tk.StringVar(value="Press Start to begin.")
        tk.Label(self.root, textvariable=self._status_var,
                 anchor="w", fg="#444444").grid(row=2, column=0, columnspan=2,
                                                sticky="ew", padx=8, pady=(0, 4))

        self._on_algo_change()

    # ── Algorithm change ──────────────────────────────────────────────────────

    def _on_algo_change(self, event=None):
        idx = self._algo_listbox.curselection()
        if not idx:
            return
        cls = ALGORITHM_REGISTRY[idx[0]]
        self._algorithm = cls()
        self._algorithm.reset()

        # Update concept label
        self._concept_var.set(self._algorithm.CONCEPT)

        # Rebuild parameter sliders
        for w in self._param_widgets:
            w.destroy()
        self._param_widgets.clear()
        self._param_vars.clear()

        for name, cfg in self._algorithm.params.items():
            var = tk.DoubleVar(value=cfg['value'])
            self._param_vars[name] = var

            row = tk.Frame(self._params_frame)
            row.pack(fill="x", pady=1)
            tk.Label(row, text=f"{name}:", width=10, anchor="w").pack(side="left")
            val_label = tk.Label(row, text=f"{cfg['value']:.2f}", width=5)
            val_label.pack(side="right")
            slider = tk.Scale(
                row, variable=var, orient="horizontal",
                from_=cfg['min'], to=cfg['max'], resolution=cfg['step'],
                showvalue=False, length=130,
                command=lambda v, n=name, lbl=val_label: self._on_param(n, v, lbl)
            )
            slider.pack(side="left", fill="x", expand=True)
            self._param_widgets += [row]

        # Show code
        import inspect
        src = inspect.getsource(cls)
        self._code_text.config(state="normal")
        self._code_text.delete("1.0", "end")
        self._code_text.insert("end", src)
        self._code_text.config(state="disabled")

    def _on_param(self, name, value, label):
        """Called when a slider moves. Updates algorithm param and label."""
        v = float(value)
        if self._algorithm and name in self._algorithm.params:
            self._algorithm.params[name]['value'] = v
        label.config(text=f"{v:.2f}")

    # ── Simulation control ────────────────────────────────────────────────────

    def _reset(self):
        self._running = False
        self._motor_pair.stop()

        # Build floor
        if self._path_type.get() == "ellipse":
            self._floor_map, sx, sy, sh = build_floor_ellipse()
        else:
            self._floor_map, sx, sy, sh = build_floor_winding()

        # Reset robot
        self._robot = Robot(sx, sy, sh)
        self._sensor = ColorSensor(self._floor_map, self._robot)

        # Reset algorithm state
        if self._algorithm:
            self._algorithm.reset()

        # Draw static floor image
        self._floor_img = floor_map_to_photoimage(self._floor_map)
        self._canvas.delete("all")
        self._canvas.create_image(0, 0, anchor="nw", image=self._floor_img)

        # Create robot polygon (will be repositioned each tick)
        self._robot_poly = self._canvas.create_polygon(
            0, 0, 0, 0, 0, 0, 0, 0,
            fill=ROBOT_COLOR, outline="#FFFFFF", width=2
        )
        # Sensor dot
        self._sensor_dot = self._canvas.create_oval(
            0, 0, 0, 0, fill=SENSOR_COLOR_OFF_LINE, outline=""
        )
        # Arrow showing heading
        self._heading_arrow = self._canvas.create_line(
            0, 0, 0, 0, fill="#FFFFFF", width=2, arrow="last"
        )

        self._draw_robot()
        self._status_var.set("Press Start to begin. Use Oval or Winding path above.")
        self._hud_var.set("light: —\nerror: —\nsteering: —")

    def _start(self):
        if not self._running:
            self._running = True
            self._status_var.set("Running…")
            self._tick()

    def _pause(self):
        self._running = False
        self._motor_pair.stop()
        self._status_var.set("Paused. Press Start to continue.")

    # ── Simulation loop ───────────────────────────────────────────────────────

    def _tick(self):
        if not self._running:
            return

        # 1. Run the selected algorithm (this is "student code")
        debug = {}
        if self._algorithm:
            try:
                debug = self._algorithm.step(self._sensor, self._motor_pair) or {}
            except Exception as e:
                self._status_var.set(f"Algorithm error: {e}")
                self._running = False
                return

        # 2. Advance robot physics
        self._robot.update(self._motor_pair, dt=TICK_MS / 1000.0)

        # 3. Check if robot fell off the canvas
        if self._robot.lost:
            self._running = False
            self._motor_pair.stop()
            self._status_var.set("Robot lost the line and went off-canvas! Press Reset.")
            return

        # 4. Redraw robot
        self._draw_robot()

        # 5. Update HUD
        hud_lines = []
        for k, v in debug.items():
            hud_lines.append(f"{k:>12}: {v}")
        self._hud_var.set("\n".join(hud_lines) if hud_lines else "")

        # 6. Schedule next frame
        self.root.after(TICK_MS, self._tick)

    # ── Rendering ─────────────────────────────────────────────────────────────

    def _draw_robot(self):
        r   = self._robot
        rad = math.radians(r.heading)
        cos_h, sin_h = math.cos(rad), math.sin(rad)

        # Robot body corners (local frame: +x=forward, +y=right)
        hw, hh = ROBOT_W / 2, ROBOT_H / 2
        local_corners = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
        world = []
        for lx, ly in local_corners:
            wx = r.x + lx * sin_h + ly * cos_h   # note: y=forward in screen
            wy = r.y - lx * cos_h + ly * sin_h
            world += [wx, wy]

        # Swap so the long axis aligns with heading
        # local: x=width, y=length; world transform:
        world2 = []
        for lx, ly in local_corners:
            # ly is along heading direction, lx is perpendicular
            wx = r.x + ly * cos_h - lx * sin_h
            wy = r.y + ly * sin_h + lx * cos_h
            world2 += [wx, wy]
        self._canvas.coords(self._robot_poly, *world2)

        # Sensor dot
        sx, sy = self._sensor._sensor_xy()
        self._canvas.coords(self._sensor_dot, sx - 4, sy - 4, sx + 4, sy + 4)
        light = self._sensor.get_reflected_light_intensity()
        color = SENSOR_COLOR_ON_LINE if light < 50 else SENSOR_COLOR_OFF_LINE
        self._canvas.itemconfig(self._sensor_dot, fill=color)

        # Heading arrow (small line from robot center forward)
        arrow_len = ROBOT_H // 2 + 6
        ax = r.x + math.cos(rad) * arrow_len
        ay = r.y + math.sin(rad) * arrow_len
        self._canvas.coords(self._heading_arrow, r.x, r.y, ax, ay)


# ── Entry point ────────────────────────────────────────────────────────────────

def main():
    root = tk.Tk()
    app = App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
