# Lego Spike Prime — Research Notes

Research and observations about Spike Prime in the context of Hobby Middle School's
robotics program and the Python curriculum we are building.

---

## Overview

Spike Prime is LEGO Education's competition-grade robotics platform for middle school.
It is programmable, autonomous-capable, and the current hardware standard for FIRST
LEGO League. It is the platform this Python curriculum is designed to target.

---

## Hardware

| Component | Details |
|---|---|
| Hub | Programmable hub with 6 ports, Bluetooth, USB, built-in gyro and accelerometer |
| Color sensor | Reflected light intensity (0–100 scale), color detection |
| Ultrasonic sensor | Distance measurement |
| Force sensor | Push/touch detection |
| Large motor | High-torque, with built-in rotation sensor |
| Medium motor | Compact, with built-in rotation sensor |
| Expansion set | Additional motors and sensors available |

Teams typically use two large motors for drive, one or more medium motors for attachments,
and a color sensor for line following. The gyro (built into the hub) is used for straight
driving and precise turns.

---

## Software and Programming

- **Spike App** — official LEGO IDE; supports block-based and MicroPython modes
- **MicroPython on hub** — programs run directly on the hub, no device required during execution
- **Python API** — `from spike import ColorSensor, MotorPair, PrimeHub` etc.
- Spike App supported through **June 30, 2031** even after hardware end-of-sales

### Key Python API methods used in this curriculum

```python
from spike import ColorSensor, MotorPair

sensor = ColorSensor('A')
motors = MotorPair('B', 'C')

sensor.get_reflected_light_intensity()   # returns 0–100
sensor.get_color()                        # returns 'black', 'white', etc.
motors.move(steering, speed)             # steering: -100 to +100, speed: 0–100
motors.stop()
```

The line follower simulator (`python-curriculum/graphical-programs/line_follower_sim.py`)
mirrors these exact method names. Algorithms written in the simulator transfer to a real
Spike Prime robot by changing only the import line and wrapping `step()` in a `while True:` loop.

---

## Timeline and End-of-Life

| Date | Event |
|---|---|
| **June 30, 2026** | Spike Prime end-of-sales — buy any additional hardware before this date |
| **June 30, 2026** | Spike App officially unsupported (new features/updates end) |
| **2026–2027 season** | Final FIRST LEGO League season using Spike Prime (Founders Edition) |
| **2027–2028 season** | LEGO Education-run competition season; Spike Prime still eligible |
| **June 30, 2031** | Spike App support fully ends |

**Practical implication:** Spike hardware purchased before June 2026 remains usable and
competition-eligible through at least the 2027–2028 season. Schools with existing Spike
inventory are not being abandoned — there is a 5+ year support window from today.

---

## FLL Competition Context

- Spike Prime is required for **FLL Founders Edition** (through 2027–2028 season)
- The traditional FLL format — autonomous robot missions, programming scoring, core values — runs on Spike
- FLL Future Edition (begins August 2026) uses the new LEGO CS & AI hardware instead
- See `platform-research/spike-vs-lego-cs-ai.md` for the full platform comparison and recommendation

---

## Why Spike Prime Is Central to This Curriculum

1. **Autonomous programming is the core skill.** Spike Prime runs programs independently
   on the hub — no device needed. This is the skill set FLL competition tests.

2. **The Python API is real Python.** MicroPython on Spike is close enough to standard
   Python that skills transfer. The simulator curriculum prepares students to write
   competition code without needing hardware access at home.

3. **Line following is a gateway skill.** The Bracket Search algorithms in this repo
   teach state machines, sensor thresholds, and timed control — the same patterns
   used to structure full FLL autonomous mission programs.

4. **Simulator → real robot pipeline.** The simulator is explicitly designed so that
   algorithm code transfers to Spike with minimal changes. Students can develop and
   test on any computer, then deploy to hardware.

---

## Known Limitations

- MicroPython on hub has no `float` division differences to worry about, but timing
  precision is coarser than a desktop Python program — `time.sleep(0.033)` is approximate
- `MotorPair.move(steering, speed)` steering range on real hardware may feel slightly
  different from the simulator due to friction, surface, and wheel grip
- Color sensor readings vary by ambient light and surface — field calibration recommended
- Hub battery affects motor speed; always test with a charged hub before competition

---

## Sources

- https://education.lego.com/en-us/products/lego-education-spike-prime-set/45678
- https://spike.legoeducation.com — Spike App download
- LEGO Education Python API reference (accessible inside Spike App)
- `platform-research/lego-cs-ai/notes.md` — CS & AI comparison
- `platform-research/spike-vs-lego-cs-ai.md` — platform recommendation
