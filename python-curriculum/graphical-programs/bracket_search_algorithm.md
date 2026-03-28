# Bracket Search Algorithm

A line-following algorithm that uses the **time it takes to rotate across the line**
to figure out where the center is, then rotates back half that time to re-center.

This is more realistic than Bang-Bang or PID because it handles **complete line loss** —
a common situation at intersections, sharp corners, or rough mat surfaces in competition.

There are two versions:
- **V1** — always searches right first; simple and effective when the robot consistently
  drifts off one side
- **V2** — starts right but doubles the search window and alternates direction if it
  doesn't find the line quickly; handles drift in either direction

---

## The Core Idea

Imagine you're blindfolded and walking along a painted stripe on the floor. You step
off the stripe, stop, and start spinning in place. The moment you feel the stripe under
your foot again, you start a timer. When you feel it end, you stop the timer — that's
how wide the stripe is at your turning radius. Spin back **half that time** and you'll
be pointing at the center.

That's exactly what this robot does.

---

## The Four States (shared by both versions)

```
         sees white (fully off line)
  ┌──────────────────────────────────────┐
  │                                      ▼
  │                              ┌──────────────┐
  │                              │  SEARCHING   │  turn until black
  │                              └──────────────┘
  │                                      │ sees black → start timer
  │                                      ▼
┌─────────┐   T/2 elapsed        ┌──────────────┐
│ FORWARD │ ◄──────────────────  │  RECENTERING │  turn back for T/2
└─────────┘                      └──────────────┘
  │                                      ▲
  │ sees white                           │ sees white again → stop timer, T = crossing time
  ▼                                      │
  │                              ┌──────────────┐
  └────────────────────────────► │   CROSSING   │  keep turning, counting time
                                 └──────────────┘
```

### FORWARD
Drive straight while the sensor reads black (or anything not completely white).
The instant the sensor sees fully white — stop and enter SEARCHING.

### SEARCHING
Stopped. Turn until the sensor sees black.
The moment black appears → start the crossing timer → enter CROSSING.

### CROSSING
Keep turning in the same direction. Count elapsed time.
The sensor is sweeping across the width of the line.
When the sensor sees white again → record `T` = time spent crossing.
Compute `half_time = T / 2`. Enter RECENTERING turning the opposite direction.

### RECENTERING
Turn the opposite direction for exactly `half_time` milliseconds.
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

## V1 vs. V2: The Difference

| | V1 | V2 |
|---|---|---|
| Search direction | Always right | Right first, then alternates |
| What happens if line not found | Keeps turning right forever | Flips direction and doubles the search window |
| Search windows | Unlimited one-direction turn | 200ms → 400ms → 800ms → ... (R, L, R, L...) |
| After recovering the line | Resets normally | Always restarts next search turning right |
| Best for | Robot that consistently drifts one way | Robot that can drift either direction |

**V1** is simpler and easier to understand. If your robot reliably drifts off the right
side of the line, V1 is all you need.

**V2** is more robust. If your robot sometimes drifts left and sometimes right — which
happens on winding tracks or after sharp corners — V2 will find the line no matter
which side it ended up on.

---

## Parameters

| Parameter | Description | Default |
|---|---|---|
| `Speed` | Forward driving speed | 28 |
| `Turn Power` | Rotation power during all turns | 40 |
| `Init Window` *(V2 only)* | First search window in milliseconds | 200 |

**Tuning notes:**
- **Turn Power too high** → T is very small, T/2 re-center has less precision
- **Turn Power too low** → slow recovery, but T measurement is more precise
- **Init Window too small (V2)** → robot flips direction too quickly, wastes time
- **Init Window too large (V2)** → robot overshoots before trying the other direction

---

## What This Teaches

| Concept | Where it appears |
|---|---|
| **State machines** | Four named states with explicit transitions |
| **Sensor thresholds** | Using `> 70` for "fully white" and `< 30` for "clearly black" |
| **Measuring with time** | Using elapsed milliseconds as a proxy for physical distance |
| **Symmetry** | T/2 puts the sensor at the midpoint of a symmetric crossing |
| **Edge case handling** | If white appears during RECENTERING, the robot overshot — restart |
| **Exponential backoff** *(V2)* | Doubling the search window is the same pattern used in network retry logic |
| **Variables tracking history** | `_crossing_ms` and `_half_time` persist between states |

---

## Connection to Real Robotics

In FLL competition, a robot following a line will eventually lose it — at a sharp corner,
an intersection, a rough seam in the mat, or when another robot bumps it. A robot that
can recover gracefully rather than driving off into a wall is dramatically more reliable.

The state machine pattern used here — explicit named states, sensor-triggered transitions,
timed actions — is the same pattern used to organize an entire FLL autonomous mission.
Each mission "step" (drive to zone A, pick up block, navigate to zone B) is a state.
Learning to write this algorithm is learning how to write mission code.

---

## Spike Prime Python Code

Both versions below run directly on a real Lego Spike Prime robot.
Adjust the port letters to match your hardware (`'A'`, `'B'`, `'C'`, etc.).

### V1 — Bracket Search (always turns right first)

```python
from spike import ColorSensor, MotorPair
import time

sensor = ColorSensor('A')   # adjust port
motors = MotorPair('B', 'C')  # adjust ports

SPEED      = 28
TURN_POWER = 40
TICK_S     = 0.033   # ~30 fps, matches simulator

# States
FORWARD     = "forward"
SEARCHING   = "searching"
CROSSING    = "crossing"
RECENTERING = "recentering"

state       = FORWARD
crossing_ms = 0.0
recenter_ms = 0.0
half_time   = 0.0

while True:
    light    = sensor.get_reflected_light_intensity()
    is_white = light > 70
    is_black = light < 30
    dt_ms    = TICK_S * 1000

    if state == FORWARD:
        if not is_white:
            motors.move(0, SPEED)
        else:
            motors.stop()
            state = SEARCHING

    elif state == SEARCHING:
        if is_black:
            crossing_ms = 0.0
            state       = CROSSING
            motors.move(TURN_POWER, 0)
        else:
            motors.move(TURN_POWER, 0)

    elif state == CROSSING:
        crossing_ms += dt_ms
        if is_white:
            half_time   = crossing_ms / 2.0
            recenter_ms = 0.0
            state       = RECENTERING
            motors.move(-TURN_POWER, 0)
        else:
            motors.move(TURN_POWER, 0)

    elif state == RECENTERING:
        recenter_ms += dt_ms
        if is_white:
            state = SEARCHING
            motors.move(TURN_POWER, 0)
        elif recenter_ms >= half_time:
            state = FORWARD
            motors.move(0, SPEED)
        else:
            motors.move(-TURN_POWER, 0)

    time.sleep(TICK_S)
```

---

### V2 — Bracket Search with Adaptive Search

```python
from spike import ColorSensor, MotorPair
import time

sensor = ColorSensor('A')     # adjust port
motors = MotorPair('B', 'C')  # adjust ports

SPEED          = 28
TURN_POWER     = 40
INIT_WINDOW_MS = 200    # first search window; doubles each time
TICK_S         = 0.033

# States
FORWARD     = "forward"
SEARCHING   = "searching"
CROSSING    = "crossing"
RECENTERING = "recentering"

state        = FORWARD
search_dir   = 1       # +1 = right, -1 = left; always starts right
window_ms    = 0.0
elapsed_ms   = 0.0
crossing_ms  = 0.0
recenter_ms  = 0.0
half_time    = 0.0

while True:
    light    = sensor.get_reflected_light_intensity()
    is_white = light > 70
    is_black = light < 30
    dt_ms    = TICK_S * 1000

    if state == FORWARD:
        if not is_white:
            motors.move(0, SPEED)
        else:
            motors.stop()
            state      = SEARCHING
            search_dir = 1               # always start right
            window_ms  = INIT_WINDOW_MS
            elapsed_ms = 0.0

    elif state == SEARCHING:
        elapsed_ms += dt_ms
        if is_black:
            crossing_ms = 0.0
            state       = CROSSING
            motors.move(int(TURN_POWER * search_dir), 0)
        elif elapsed_ms >= window_ms:
            search_dir *= -1             # flip direction
            window_ms  *= 2              # double the window
            elapsed_ms  = 0.0
            motors.move(int(TURN_POWER * search_dir), 0)
        else:
            motors.move(int(TURN_POWER * search_dir), 0)

    elif state == CROSSING:
        crossing_ms += dt_ms
        if is_white:
            half_time   = crossing_ms / 2.0
            recenter_ms = 0.0
            state       = RECENTERING
            motors.move(-int(TURN_POWER * search_dir), 0)
        else:
            motors.move(int(TURN_POWER * search_dir), 0)

    elif state == RECENTERING:
        recenter_ms += dt_ms
        if is_white:
            motors.stop()
            state      = SEARCHING
            search_dir = 1               # reset to right-first
            window_ms  = INIT_WINDOW_MS
            elapsed_ms = 0.0
        elif recenter_ms >= half_time:
            state = FORWARD
            motors.move(0, SPEED)
        else:
            motors.move(-int(TURN_POWER * search_dir), 0)

    time.sleep(TICK_S)
```

---

## Transferring from Simulator to Real Robot

The only differences between the simulator code and the Spike Prime code above are:

1. `from spike import ColorSensor, MotorPair` replaces the simulator's built-in classes
2. `TICK_MS` (simulator constant) becomes `TICK_S * 1000` where `TICK_S = 0.033`
3. The `step()` method body becomes a `while True:` loop with `time.sleep(TICK_S)` at the end
4. Parameters (`Speed`, `Turn Power`) become plain constants at the top

Start with the same values you tuned in the simulator. On a real robot you may need to
adjust `TURN_POWER` slightly — physical friction and surface grip differ from the simulation.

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

### Exercise 4 — V1 vs. V2 Comparison
- Run both algorithms on the Winding track. Does one complete laps more reliably?
- Force V1 to fail: find a curve where the robot drifts left and gets lost.
  Does V2 recover where V1 doesn't?
- What is the cost of V2's extra complexity?

### Exercise 5 — Init Window Tuning (V2)
- Set Init Window to 50ms. What happens on the Winding track?
- Set Init Window to 400ms. How does recovery behavior change?
- What is the right value for your track?

### Exercise 6 — Transfer to a Real Robot
Replace the import at the top of either Spike Prime code block with your actual port
letters and run it on a real mat. How do your simulator Turn Power values compare?
