# Graphical Python Programs — Scaffolding Ideas

Simple, visual Python programs designed to teach one concept at a time.
Target audience: middle schoolers with little or no prior text-based coding experience.

## Design Principles
- Visual output from the very first run — students see something immediately
- One new concept per program
- Short programs (20–60 lines) — readable in a single sitting
- Concepts map to real robotics skills (movement, decisions, sensing, loops)

## Candidate Programs

| Program | Concept Taught | Library | Robotics Connection |
|---|---|---|---|
| Draw a square | Loops + turtle movement | `turtle` | Robot driving a path |
| Color picker | User input + conditionals | `turtle` / `tkinter` | Sensor-based decisions |
| Bouncing ball | Coordinates + velocity | `turtle` | Object tracking |
| Simple maze | Functions + recursion | `turtle` | Path planning |
| Stoplight sim | State machines | `tkinter` | Robot state/behavior |
| Countdown timer | Time + display update | `tkinter` | Match timer awareness |
| Joystick grid | Event handling | `tkinter` | Manual robot control |

## Libraries to Consider
- `turtle` — built into Python, great for movement metaphors
- `tkinter` — built into Python, good for buttons/input/state
- `pygame` — more powerful but requires install; better for older/advanced students
