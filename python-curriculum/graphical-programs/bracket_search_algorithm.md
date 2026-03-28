# Bracket Search Algorithm

A line-following algorithm that uses the **time it takes to rotate across the line**
to figure out where the center is, then rotates back half that time to re-center.

This is more realistic than Bang-Bang or PID because it handles **complete line loss** —
a common situation at intersections, sharp corners, or rough mat surfaces in competition.

---

## The Core Idea

Imagine you're blindfolded and walking along a painted stripe on the floor. You step
off the stripe, stop, and start spinning in place. The moment you feel the stripe under
your foot again, you start a timer. When you feel it end, you stop the timer — that's
how wide the stripe is at your turning radius. Spin back **half that time** and you'll
be pointing at the center.

That's exactly what this robot does.

---

## The Four States

```
         sees white (fully off line)
  ┌──────────────────────────────────────┐
  │                                      ▼
  │                              ┌──────────────┐
  │                              │  SEARCHING   │  turn right until black
  │                              └──────────────┘
  │                                      │ sees black → start timer
  │                                      ▼
┌─────────┐   T/2 elapsed        ┌──────────────┐
│ FORWARD │ ◄──────────────────  │  RECENTERING │  turn left for T/2
└─────────┘                      └──────────────┘
  │                                      ▲
  │ sees white                           │ sees white again → stop timer, T = crossing time
  ▼                                      │
  │                              ┌──────────────┐
  └────────────────────────────► │   CROSSING   │  keep turning right, counting time
                                 └──────────────┘
```

### FORWARD
Drive straight while the sensor reads black (or anything not completely white).
The instant the sensor sees fully white — stop and enter SEARCHING.

### SEARCHING
Stopped. Turn right in place until the sensor sees black.
This means the right edge of the line has rotated under the sensor.
The moment black appears → start the crossing timer → enter CROSSING.

### CROSSING
Keep turning right. Count the elapsed time.
The sensor is now sweeping across the width of the line.
The moment the sensor sees white again → the line has been fully crossed.
Record `T` = time spent crossing. Compute `half_time = T / 2`.
Enter RECENTERING turning left.

### RECENTERING
Turn left for exactly `half_time` milliseconds.
This backs up halfway across the line — putting the sensor over the center.
If white is seen unexpectedly (overshot), restart SEARCHING immediately.
When the timer expires → enter FORWARD.

---

## Why T/2 Works

When the sensor crosses the line from one edge to the other, it sweeps across the
full width. The center of the line is exactly halfway through that crossing — so
turning back for half the crossing time points the robot at the center.

```
  edge         center        edge
   |              |             |
   |←── T/2 ─────|──── T/2 ────|
   |◄──────────── T ────────────|
```

This is proportional reasoning: the robot doesn't need to know the line width in
advance — it measures it dynamically every single crossing.

---

## Parameters

| Parameter | Description | Default |
|---|---|---|
| `Speed` | Forward driving speed | 28 |
| `Turn Power` | Rotation power during all turns | 40 |

**Tuning notes:**
- **Turn Power too high** → the robot sweeps across the line in fewer ticks, making
  T a very small number. The T/2 re-center has less precision.
- **Turn Power too low** → the robot turns slowly and takes a long time to recover,
  but the T measurement is more precise.
- **Speed** only affects FORWARD. It does not affect the crossing measurement.

---

## What This Teaches

| Concept | Where it appears |
|---|---|
| **State machines** | Four named states with explicit transitions |
| **Sensor thresholds** | Using `> 70` for "fully white" and `< 30` for "clearly black" |
| **Measuring with time** | Using elapsed milliseconds as a proxy for physical distance |
| **Symmetry** | T/2 puts the sensor at the midpoint of a symmetric crossing |
| **Edge case handling** | If white appears during RECENTERING, the robot overshot — restart |
| **Variables tracking history** | `_crossing_ms` and `_half_time` persist between states |

The key insight students should take away: **you can measure physical distance indirectly
using time and speed**. This principle appears everywhere in robotics — calculating how
far a robot has traveled, how far it has turned, and where it is on a map.

---

## Connection to Real Robotics

In FLL competition, a robot following a line will eventually lose it — at a sharp corner,
an intersection, a rough seam in the mat, or when another robot bumps it. A robot that
can recover gracefully rather than driving off into a wall is dramatically more reliable.

The state machine pattern used here — explicit named states, sensor-triggered transitions,
timed actions — is the same pattern used to organize an entire FLL autonomous mission.
Each mission "step" (drive to zone A, pick up block, navigate to zone B) is a state.
Learning to write this algorithm is learning how to write mission code.

The Spike Prime Python API uses this same approach. A real robot version looks nearly
identical to the simulator code, with just the import line changed:

```python
# Simulator version (runs in line_follower_sim.py):
# ColorSensor and MotorPair are provided automatically

# Real Lego Spike Prime version:
from spike import ColorSensor, MotorPair
import time

sensor = ColorSensor('A')
motors = MotorPair('B', 'C')

# Then the step() logic runs inside a while True loop:
while True:
    light = sensor.get_reflected_light_intensity()
    # ... same state machine code ...
    time.sleep(0.033)
```

---

## Algorithm Code

```python
class BracketSearchAlgorithm(Algorithm):
    NAME    = "Bracket Search"
    CONCEPT = "State machine — uses crossing time to estimate line center."

    FORWARD     = "forward"
    SEARCHING   = "searching"
    CROSSING    = "crossing"
    RECENTERING = "recentering"

    def __init__(self):
        super().__init__()
        self.params = {
            'Speed':      {'value': 28, 'min': 5,  'max': 60,  'step': 5},
            'Turn Power': {'value': 40, 'min': 10, 'max': 100, 'step': 5},
        }

    def reset(self):
        self._state       = self.FORWARD
        self._crossing_ms = 0.0   # timer: how long we've been crossing the line
        self._recenter_ms = 0.0   # timer: how long we've been recentering
        self._half_time   = 0.0   # T/2 — target recentering duration

    def step(self, color_sensor, motor_pair):
        light    = color_sensor.get_reflected_light_intensity()
        is_white = light > 70    # completely off the line
        is_black = light < 30    # clearly on the line

        speed = self.params['Speed']['value']
        turn  = self.params['Turn Power']['value']
        dt_ms = TICK_MS          # milliseconds per simulation tick

        if self._state == self.FORWARD:
            if not is_white:
                motor_pair.move(0, speed)       # still on black — go forward
            else:
                motor_pair.stop()               # fell off — stop and search
                self._state = self.SEARCHING

        elif self._state == self.SEARCHING:
            if is_black:
                self._crossing_ms = 0.0         # found the edge — start timer
                self._state       = self.CROSSING
                motor_pair.move(turn, 0)        # keep turning right
            else:
                motor_pair.move(turn, 0)        # still on white — keep turning

        elif self._state == self.CROSSING:
            self._crossing_ms += dt_ms
            if is_white:
                # Crossed the full line — T/2 is the center
                self._half_time   = self._crossing_ms / 2.0
                self._recenter_ms = 0.0
                self._state       = self.RECENTERING
                motor_pair.move(-turn, 0)       # turn back left
            else:
                motor_pair.move(turn, 0)        # still crossing — keep going

        elif self._state == self.RECENTERING:
            self._recenter_ms += dt_ms
            if is_white:
                # Overshot — went off the other side; search again
                self._state = self.SEARCHING
                motor_pair.move(turn, 0)
            elif self._recenter_ms >= self._half_time:
                self._state = self.FORWARD      # centered — go!
                motor_pair.move(0, speed)
            else:
                motor_pair.move(-turn, 0)       # keep turning left

        return {
            'state':    self._state,
            'light':    light,
            'cross_ms': f"{self._crossing_ms:.0f}",
            'half_ms':  f"{self._half_time:.0f}",
            'rectr_ms': f"{self._recenter_ms:.0f}",
        }
```

---

## Student Exercises

### Exercise 1 — Trace the States on Paper
Before running the sim, draw the four states as boxes and draw arrows between them.
Label each arrow with what causes the transition (which sensor reading, which timer).
Then run the simulator and watch the HUD — does your diagram match what you see?

### Exercise 2 — What Does T Tell You?
- Run the Oval track. Look at `cross_ms` in the HUD. Is it consistent?
- Switch to the Winding track. Does `cross_ms` change on tight curves vs. straight sections?
- Why might T be different in different parts of the track?

### Exercise 3 — Turn Power vs. Precision
- Set Turn Power to 80. Run the oval. Does the robot re-center accurately?
- Set Turn Power to 15. What changes?
- What is the trade-off between a fast turn and an accurate T measurement?

### Exercise 4 — Winding Track Challenge
- Run the Winding track. Does the robot complete a full lap?
- If it gets stuck, which state does it get stuck in?
- Adjust Turn Power and Speed until it completes the winding track reliably.

### Exercise 5 — Extend It
The robot always turns right first when it loses the line. This works if the robot
consistently drifts off the same side, but not if it can drift either way.

Modify the algorithm to **remember which side the robot last fell off**, and search
that direction first next time. You'll need one extra variable in `reset()`.

### Exercise 6 — Transfer to a Real Robot
On a real Spike Prime robot, replace the import at the top and wrap the `step()` body
in a `while True:` loop. The `TICK_MS` constant becomes a `time.sleep(0.033)` call.
Try it on a real mat — how do your simulator Turn Power values compare to the robot?
