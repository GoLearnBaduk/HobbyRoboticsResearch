# Line-Following Robot Simulator

A visual Python program that simulates a robot following a black line on a white floor.
You can watch different control algorithms in action, tweak their settings with sliders,
and read the exact code each algorithm uses — all without touching a physical robot.

## How to Run

```
python3 line_follower_sim.py
```

Requires Python 3.6 or newer. No extra packages needed — uses only Python's built-in
`tkinter`, `math`, and `base64` libraries.

---

## What You See

```
┌─────────────────────────────────────────────┬──────────────────────────┐
│                                             │  ALGORITHM               │
│                                             │  Bang-Bang (On/Off)      │
│         Simulation Canvas                  │  Proportional (P)        │
│                                             │  PD Control              │
│   [robot moving on black line track]        │  Center-Follow           │
│                                             │                          │
│   Sensor dot:  red  = on the line           │  PARAMETERS              │
│               green = off the line          │  Kp: [slider]  0.80      │
│   Arrow:  shows which way robot faces       │                          │
│                                             │  SENSOR & CONTROL        │
│                                             │  light:    73            │
│                                             │  error:   +23            │
│                                             │  steering: +18           │
│                                             │                          │
│                                             │  ALGORITHM CODE          │
│                                             │  [scrollable source]     │
├─────────────────────────────────────────────┴──────────────────────────┤
│  [▶ Start]  [⏸ Pause]  [↺ Reset]    Path:  ● Oval   ○ Winding         │
└─────────────────────────────────────────────────────────────────────────┘
```

**Left side** — The simulation. The blue rectangle is the robot. The small dot just
ahead of it is the color sensor. Watch it change from green to red as it crosses the line.

**Right side** — Controls and information. Pick an algorithm from the list, adjust its
parameters with the sliders, and read its source code in the panel below.

**Bottom** — Start, pause, and reset the simulation. Switch between the Oval track
(smooth, good for learning) and the Winding track (tighter turns, more challenging).

---

## How the Simulation Works

### The Floor

The floor is stored as a large grid of numbers — one number per pixel, where `255` means
white and `20` means black. This is called a **bytearray** in Python.

```python
floor_map = bytearray([240] * (700 * 450))   # 315,000 pixels, all near-white
```

When the program starts, it draws the track by painting black circles along a curve,
directly into this array. The oval track uses the equation for an ellipse; the winding
track uses **Bezier curves** — the same math used in graphic design software.

### The Color Sensor

The sensor doesn't have a camera — it just reads the brightness at one small spot on
the floor, directly ahead of the robot:

```python
# Look up the pixel at the sensor's current position
pixel_value = floor_map[sensor_y * CANVAS_W + sensor_x]

# Convert 0-255 to 0-100 (Lego scale)
light_intensity = int(pixel_value / 255 * 100)
```

The sensor returns values on a 0–100 scale:
- **~5** = fully on the black line
- **~95** = fully on the white floor
- **~50** = right on the edge of the line

The sensor averages a small 3×3 patch of pixels rather than a single point.
This simulates the physical footprint of a real sensor.

### The Robot's Movement

The robot is modeled as a **differential-drive** vehicle — two independently powered
wheels, like a Lego robot. This is the same math the Spike Prime firmware uses.

When an algorithm calls `motor_pair.move(steering, speed)`:

```
left_wheel_power  = speed - (steering × 0.5)
right_wheel_power = speed + (steering × 0.5)

forward_speed = average of both wheels
turn_rate     = (right - left) / wheel_base_distance
```

If steering is `0`, both wheels spin equally and the robot goes straight.
If steering is `+50`, the right wheel spins faster and the robot curves right.

Every 33 milliseconds (about 30 times per second), the robot's position and heading
are updated based on these values. This is called the **simulation loop**.

### The Simulation Loop

Each frame, the program does these steps in order:

```
1. Call algorithm.step()   → algorithm reads sensor, commands motors
2. Update robot position   → physics math moves the robot
3. Check if robot is lost  → stop if it goes off-canvas
4. Redraw the robot        → move the blue rectangle on screen
5. Update the HUD          → show current sensor/control values
6. Schedule next frame     → wait 33ms, then repeat
```

This loop structure — read sensor, decide, command motors, repeat — is the same
structure used in all real robot programs.

### The Lego-Compatible API

The `ColorSensor` and `MotorPair` classes in this simulator use the same method names
as the real Lego Spike Prime Python library. This means an algorithm written here can
run on a physical robot by changing just the import line at the top:

```python
# In the simulator:
# ColorSensor and MotorPair are provided automatically

# On a real Lego Spike Prime robot, you would add:
from spike import ColorSensor, MotorPair
sensor = ColorSensor('A')          # 'A' = the port the sensor is plugged into
motors = MotorPair('B', 'C')       # 'B', 'C' = the motor ports
```

The `step()` method of your algorithm works identically in both places.

---

## The Four Algorithms

### 1. Bang-Bang (On/Off)

The simplest possible approach: if the sensor sees black, turn one way;
if it sees white, turn the other. There are only two states — full left or full right.

```python
if color_sensor.get_color() == 'black':
    motor_pair.move(-50, 30)   # turn left
else:
    motor_pair.move(50, 30)    # turn right
```

**Result:** The robot zigzags constantly. It works, but it's jerky and slow.
This is called **oscillation** — the robot overshoots the line and has to correct,
then overshoots again in the other direction, forever.

**Real-world use:** Bang-bang control is used where simplicity matters more than
smoothness — like a thermostat (heat is either fully on or fully off).

---

### 2. Proportional (P Control)

Instead of two states, proportional control uses a continuous value. The idea:
the further the sensor is from the target, the harder the robot steers to correct.

```
target = 50      (we want the sensor sitting on the edge of the line)
error  = sensor_reading - target
steering = Kp × error
```

If the sensor reads `70` (mostly white, too far right), `error = +20`, and the robot
steers right to get back. If it reads `30` (mostly black, too far left), `error = -20`,
and it steers left. If it reads `50` exactly, `error = 0` and it goes straight.

**Kp** (the "proportional gain") controls how strongly the robot reacts to error.

- **Kp too low:** Robot reacts slowly, drifts wide on curves
- **Kp too high:** Robot overcorrects and starts oscillating again
- **Kp just right:** Smooth, responsive tracking

**Result:** Much smoother than Bang-Bang. Can still oscillate if Kp is too high.

---

### 3. PD Control

PD control adds a second term — the **derivative** — that looks at how the error is
*changing*, not just what it is right now.

```
derivative = error - last_error    (how much did error change since last frame?)
steering   = Kp × error + Kd × derivative
```

If the error is shrinking fast (robot is already correcting well), the derivative
term is negative, which reduces the steering command. This prevents overshooting.

Think of it like a car's shock absorbers: the spring (Kp) pushes the wheel down,
but the shock absorber (Kd) slows it down so it doesn't bounce.

**Kd** controls how much damping to apply:

- **Kd = 0:** Same as pure P control
- **Kd too high:** Robot becomes sluggish and resists turning
- **Kd right:** Smooth tracking with almost no oscillation

**Result:** The best-performing algorithm in the simulator. This is the standard
approach for line-following in robotics competitions.

> **Note:** The full version is PID control, which adds an "I" (integral) term
> that corrects for persistent small errors. You could extend `PDAlgorithm` to
> add this as a challenge.

---

### 4. Center-Follow (Dual Sample)

The other three algorithms follow the *edge* of the line. This one tries to follow
the *center*. It takes two sensor readings side by side and compares them:

```
left_sample  = brightness at (sensor position + offset to the left)
right_sample = brightness at (sensor position + offset to the right)
error        = right_sample - left_sample
```

If both samples are equal, the robot is centered over the line. If the right sample
is darker (more line on the right), steer right to re-center.

**Offset** controls how far apart the two sample points are.

**Result:** Very stable on wide lines. Adjust Offset to match the line width.
This approach scales well to robots with multiple physical sensors.

---

## How to Write Your Own Algorithm

Copy this template into `line_follower_sim.py`, above the `ALGORITHM_REGISTRY` list,
and add your class name to the registry:

```python
class MyAlgorithm(Algorithm):
    """
    Describe what your algorithm does and what concept it teaches.
    """
    NAME        = "My Algorithm"
    DESCRIPTION = "One-line description for the UI."
    CONCEPT     = "What concept does this teach?"

    def __init__(self):
        super().__init__()
        # Add sliders by defining params. Each key becomes a slider in the UI.
        self.params = {
            'My Param': {'value': 1.0, 'min': 0.0, 'max': 5.0, 'step': 0.1},
            'Speed':    {'value': 28,  'min': 5,   'max': 60,  'step': 5},
        }

    def reset(self):
        # Reset any state variables here (called when sim resets or algo is selected)
        pass

    def step(self, color_sensor, motor_pair):
        # Read parameters from the sliders
        my_value = self.params['My Param']['value']
        speed    = self.params['Speed']['value']

        # Read the sensor
        light = color_sensor.get_reflected_light_intensity()  # 0-100
        # OR: color = color_sensor.get_color()  # 'black' or 'white'

        # Compute a steering value
        error    = light - 50
        steering = my_value * error
        steering = max(-100, min(100, steering))  # clamp to valid range

        # Command the motors
        motor_pair.move(steering, speed)

        # Return values to show in the HUD (any dict you like)
        return {'light': light, 'error': round(error, 1), 'steering': round(steering, 1)}


# Add to the registry so it appears in the UI:
ALGORITHM_REGISTRY = [
    BangBangAlgorithm,
    ProportionalAlgorithm,
    PDAlgorithm,
    CenterFollowAlgorithm,
    MyAlgorithm,       # ← add your class here
]
```

---

## Student Exercises

Work through these in order. Each one builds on the last.

### Exercise 1 — Observe and Compare
1. Run the simulator with the **Oval** track
2. Select **Bang-Bang** and press Start. Watch the robot for 30 seconds.
   - Does the robot wobble? How much?
   - What does the `steering` value in the HUD do? Does it ever have an in-between value?
3. Switch to **Proportional**. What changes?
4. Switch to **PD Control**. How is it different from Proportional?
5. Write down one sentence describing each algorithm's behavior in your own words.

---

### Exercise 2 — Tuning Kp
1. Select **Proportional** and press Start on the **Oval** track
2. Set `Kp = 0.1` — what happens? Does the robot stay on the line through curves?
3. Gradually increase Kp. At what value does the robot start to oscillate (wobble)?
4. Find the "best" Kp for the oval track. Write it down.
5. Switch to the **Winding** track. Does your best Kp still work? Why or why not?

**Think about:** Why does a tighter turn require a higher Kp (or does it)?

---

### Exercise 3 — Adding the Derivative
1. Select **PD Control** and set `Kd = 0`. Notice the robot behaves like P control.
2. Now set `Kp` high enough to cause oscillation on the Oval track.
3. With the robot oscillating, gradually increase `Kd`. What happens to the wobble?
4. Find a Kp + Kd combination that runs smoothly on the Winding track.

**Think about:** What is the derivative actually measuring? (Hint: it's the *change*
in error, which is related to how fast the robot is rotating toward or away from the line.)

---

### Exercise 4 — Write a Faster Algorithm
The default speed is 28. Can you make the robot complete a lap faster without losing
the line?

1. Start with **PD Control** and try increasing the `Speed` slider.
2. At what speed does the robot start losing the line on curves?
3. Write a new algorithm class called `FastFollower` that uses a higher base speed
   but also increases steering gain to compensate for the faster movement.
4. Add it to `ALGORITHM_REGISTRY` and test it.

---

### Exercise 5 — Write a Bang-Bang+ Algorithm
The standard Bang-Bang algorithm only has two steering states: full left or full right.

Write a new algorithm called `BangBangPlus` that has **three** states:
- If `light < 20`: full left turn (deep on the line)
- If `light > 80`: full right turn (far from the line)
- If `20 <= light <= 80`: go straight with a small correction

Does this perform better than the original Bang-Bang? Why or why not?

---

### Exercise 6 — Transfer to a Real Robot
If you have access to a Lego Spike Prime robot with a color sensor, try this:

1. Take the `step()` method from your best-performing algorithm in the simulator
2. Create a new file on your robot with this structure:

```python
from spike import ColorSensor, MotorPair
import time

sensor = ColorSensor('A')    # adjust port letter to match your robot
motors = MotorPair('B', 'C') # adjust port letters to match your robot

Kp = 0.9   # start with your simulator values
Kd = 0.4
last_error = 0

while True:
    light      = sensor.get_reflected_light_intensity()
    error      = light - 50
    derivative = error - last_error
    steering   = Kp * error + Kd * derivative
    steering   = max(-100, min(100, steering))
    motors.move(steering, 30)
    last_error = error
    time.sleep(0.033)   # ~30 fps, same as simulator
```

3. Do your simulator Kp and Kd values work on the real robot?
4. What do you need to change? Why might the values be different?

---

## Key Vocabulary

| Term | Meaning |
|---|---|
| **Sensor** | A device that measures the environment (here: reflected light, 0-100) |
| **Actuator** | A device that takes action (here: the motors) |
| **Error** | The difference between where you are and where you want to be |
| **Control loop** | Read sensor → compute correction → command actuator → repeat |
| **Bang-bang control** | Binary on/off response to error |
| **Proportional control** | Response is proportional (linearly scaled) to error |
| **Derivative** | The rate of change — how fast error is growing or shrinking |
| **PD / PID control** | Combines proportional and derivative (and optionally integral) terms |
| **Oscillation** | When a robot over-corrects back and forth without settling |
| **Gain (Kp, Kd)** | A multiplier that controls how strongly a term affects the output |
| **Differential drive** | A robot steered by spinning its two wheels at different speeds |
| **Simulation loop** | The repeated cycle: update state → render → wait → repeat |

---

## Going Further

- **Add an integral term** to `PDAlgorithm` to make it full PID. The integral
  accumulates error over time and corrects for steady-state drift.
- **Add a lap counter** by detecting when the robot crosses a specific position.
- **Add a graph** that plots the error and steering values over time using `tkinter Canvas`.
- **Design your own track** by modifying the Bezier control points in `build_floor_winding()`.
- **Simulate sensor noise** by adding a small random value to the sensor reading
  and observing how each algorithm handles it.
