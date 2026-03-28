# Bracket Search Algorithm

A line-following algorithm that uses timed turning to bracket the line rather than
continuously tracking it. The robot drives forward until it loses the line, then uses
a search-and-recenter strategy to find it again.

This algorithm is more realistic than Bang-Bang because it models what a robot must
do when it genuinely loses the line entirely — a common situation in competition.

---

## The Core Idea

Instead of reacting to where the sensor is *right now*, this algorithm reasons about
*time*: how long did it take to find the line? That duration tells the robot how far
it drifted, and it uses half that time to steer back toward center.

Think of it like this: if you close your eyes and walk past a doorway, you can figure
out roughly where the doorway is by how long you were "in the open." Turn back for
half that time and you'll be near the center of the doorway.

---

## State Machine

The algorithm has four distinct states. At any moment, the robot is in exactly one of them.

```
                    ┌──────────────────────────────────────────┐
                    │                                          │
                    ▼                                          │
              ┌──────────┐   loses line (sees white)   ┌──────────────┐
              │ FORWARD  │ ─────────────────────────── │  SEARCHING   │
              └──────────┘                             └──────────────┘
                    ▲                                         │
                    │                                   finds black
                    │                                         │
              ┌──────────┐   still black               ┌──────────────┐
              │  VERIFY  │ ◄────────────────────────── │  RECENTERING │
              └──────────┘                             └──────────────┘
                    │
              sees white again
                    │
                    └──────────────────────────► back to SEARCHING
```

### State Descriptions

**FORWARD**
Robot drives straight at a fixed speed. The sensor reads black.
Every tick, if the sensor goes white → transition to SEARCHING.

**SEARCHING**
Robot has lost the line. It first stops completely, then turns in place (starting right)
and counts time.

- If it finds black before the search window expires:
  → record the elapsed turn time as `T`
  → transition to RECENTERING

- If the search window expires without finding black:
  → flip the turn direction (right → left, left → right)
  → multiply the search window by the growth factor (e.g. 1.5×)
  → keep searching in the new direction
  → this repeats, growing the window each flip, until black is found

**RECENTERING**
Robot turns in the *opposite* direction from the last search for exactly `T / 2` ticks.
The goal is to steer back to the center of the line.
When the timer expires → transition to VERIFY.

**VERIFY**
Robot moves forward for one tick and checks the sensor.
- Black → back to FORWARD (successfully recentered)
- White → something went wrong with timing; restart SEARCHING
  (this can happen if the line is very thin or the robot is moving fast)

---

## Parameters

| Parameter | Description | Suggested Default |
|---|---|---|
| `Speed` | Forward driving speed | 28 |
| `Turn Power` | Steering power during search and recenter | 60 |
| `Initial Window (ms)` | How long to search before first flip | 200 ms |
| `Growth Factor` | Multiplier applied to window each flip | 1.5× |

**Tuning notes:**
- If the robot frequently misses during VERIFY, reduce Speed or increase Turn Power
- If the search window grows too fast and overshoots, reduce Growth Factor toward 1.2×
- Initial Window should be just long enough to sweep across the line width at the
  current Turn Power — too short and it will flip constantly; too long and recovery is slow

---

## What This Teaches

| Concept | Where it appears |
|---|---|
| **State machines** | The four named states — the robot behaves differently in each |
| **Timed actions** | Using elapsed time instead of sensor value to drive decisions |
| **Symmetry / proportional correction** | Turning back for T/2 to re-center |
| **Adaptive search** | Growing the search window linearly when the line isn't found |
| **Edge cases** | The VERIFY state catching timing failures |
| **Variables tracking history** | `last_turn_ms`, `search_direction`, `window_ms` |

This is a significant step up from Proportional or PD control because the robot
maintains **state across multiple frames** — it has to remember what it was doing and
why. This is closer to real competition robot code than any of the single-tick algorithms.

---

## Connection to Real Robotics

In FLL competition, robots frequently lose the line at intersections, around sharp
corners, or when the mat has surface variation. A robot that can recover from a
complete line-loss — rather than just tracking an edge — is far more robust.

The bracket search strategy (sometimes called "lost-line recovery") is a standard
technique taught in robotics programs. Teams often tune the Initial Window and
Growth Factor empirically during practice runs on their actual competition mat.

The state machine pattern used here — explicit named states, clear transitions,
guarded by sensor conditions — is the same pattern used to organize entire autonomous
robot programs in FLL. Learning it on a simple problem (line recovery) makes it
much easier to apply to a full mission sequence.

---

## Algorithm Skeleton

This is the structure students will implement in `line_follower_sim.py`:

```python
class BracketSearchAlgorithm(Algorithm):
    NAME    = "Bracket Search"
    CONCEPT = "State machine with timed search and proportional re-centering."

    # States
    FORWARD     = "forward"
    SEARCHING   = "searching"
    RECENTERING = "recentering"
    VERIFY      = "verify"

    def __init__(self):
        super().__init__()
        self.params = {
            'Speed':           {'value': 28,  'min': 5,   'max': 60,  'step': 5},
            'Turn Power':      {'value': 60,  'min': 20,  'max': 100, 'step': 5},
            'Initial Window':  {'value': 200, 'min': 50,  'max': 500, 'step': 25},
            'Growth Factor':   {'value': 1.5, 'min': 1.1, 'max': 3.0, 'step': 0.1},
        }

    def reset(self):
        self._state          = self.FORWARD
        self._search_dir     = 1          # +1 = right, -1 = left
        self._window_ms      = 0          # current search window duration
        self._elapsed_ms     = 0          # time spent in current search
        self._turn_time_ms   = 0          # recorded turn time (used for T/2 recenter)
        self._recenter_ms    = 0          # time spent recentering

    def step(self, color_sensor, motor_pair):
        black = color_sensor.get_color() == 'black'
        speed      = self.params['Speed']['value']
        turn       = self.params['Turn Power']['value']
        init_win   = self.params['Initial Window']['value']
        growth     = self.params['Growth Factor']['value']
        dt_ms      = TICK_MS   # milliseconds per tick

        if self._state == self.FORWARD:
            if black:
                motor_pair.move(0, speed)
            else:
                # Lost the line — start searching right
                self._state      = self.SEARCHING
                self._search_dir = 1
                self._window_ms  = init_win
                self._elapsed_ms = 0
                motor_pair.stop()                        # stop before turning
                self._state      = self.SEARCHING

        elif self._state == self.SEARCHING:
            self._elapsed_ms += dt_ms
            if black:
                # Found it — record time, start recentering
                self._turn_time_ms  = self._elapsed_ms
                self._recenter_ms   = 0
                self._state         = self.RECENTERING
                motor_pair.move(-turn * self._search_dir, speed // 2)
            elif self._elapsed_ms >= self._window_ms:
                # Timed out — flip direction, grow window
                self._search_dir *= -1
                self._window_ms  *= growth
                self._elapsed_ms  = 0
                motor_pair.move(turn * self._search_dir, speed // 2)
            else:
                motor_pair.move(turn * self._search_dir, speed // 2)

        elif self._state == self.RECENTERING:
            self._recenter_ms += dt_ms
            if self._recenter_ms >= self._turn_time_ms / 2:
                self._state = self.VERIFY
                motor_pair.move(0, speed)
            else:
                motor_pair.move(-turn * self._search_dir, speed // 2)

        elif self._state == self.VERIFY:
            if black:
                self._state = self.FORWARD
                motor_pair.move(0, speed)
            else:
                # Timing was off — restart search
                self._state      = self.SEARCHING
                self._window_ms  = init_win
                self._elapsed_ms = 0
                motor_pair.move(turn * self._search_dir, speed // 2)

        return {
            'state':    self._state,
            'dir':      'R' if self._search_dir > 0 else 'L',
            'elapsed':  round(self._elapsed_ms),
            'window':   round(self._window_ms),
        }
```

---

## Student Exercises

### Exercise 1 — Trace the State Machine
Before running the simulation, draw the state machine on paper with your own labels.
- What are the four states?
- What causes each transition?
- What does the robot do (motor command) in each state?

Then run the simulation and watch the HUD. Can you see the state changing?

### Exercise 2 — Tune the Initial Window
- Set Initial Window very small (50ms). What happens?
- Set it very large (400ms). What happens?
- Find the smallest Initial Window that reliably finds the line on the first flip.

### Exercise 3 — Compare Recovery Styles
Run Bracket Search and Bang-Bang side by side (use Reset to switch).
- Which one recovers faster after a sharp corner?
- Which one is smoother on the straight sections?
- Which one would you trust more in a competition?

### Exercise 4 — What Happens at VERIFY?
The VERIFY state catches a specific failure. Can you design a test to trigger it?
Hint: what combination of Speed and Initial Window would cause VERIFY to see white?

### Exercise 5 — Extend It
The current algorithm always starts searching right. Modify it to remember which
direction it last found the line, and start searching that way next time.
Is this better? Under what circumstances would it be worse?
