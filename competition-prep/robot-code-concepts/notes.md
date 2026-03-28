# Robot Code Concepts

Map competition requirements back to Python skills students need to learn.

## Core Concepts Needed

| Concept | Why It Matters for Competition |
|---|---|
| Loops | Repeated motor actions, sensor polling |
| Conditionals | Responding to sensor input, stopping at lines/walls |
| Functions | Reusable movement sequences (drive forward X cm, turn 90°) |
| Variables | Tracking state, distance, score |
| Timing | Timed actions, delays between moves |
| State machines | Autonomous mission phases |
| Classes (advanced) | Robot abstraction layer, cleaner competition code |

## Python-to-Robot Mappings
- `for` loop → drive a fixed path
- `while` loop → keep checking sensor until condition met
- `if sensor.value > threshold` → line following, obstacle avoidance
- Function `turn_left(degrees)` → reusable maneuver blocks
