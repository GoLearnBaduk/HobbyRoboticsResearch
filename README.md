# Hobby Middle School Robotics Research

## Goals

This project supports research and curriculum planning for Hobby Middle School's robotics program. The primary objectives are:

1. **Evaluate curriculum platforms** — Compare Lego's new Computer Science and AI project against the current Lego Spike program to determine which best serves students next year.
2. **Introduce Python programming** — Assess the feasibility and approach for teaching Python to middle schoolers as part of or alongside the robotics program.
3. **Build scaffolding materials** — Develop simple, graphical Python programs that give students foundational programming skills that translate directly to robotics competition preparation.

## Context

Middle school students benefit from visual, interactive feedback when learning to code. Graphical Python programs (using libraries like `turtle`, `pygame`, or `tkinter`) bridge the gap between block-based programming (Spike/Scratch) and the text-based Python used in robotics competitions. The goal is a progression:

```
Block-based (Spike) → Graphical Python scaffolding → Competition robotics code
```

---

## Folder Structure

```
HobbyRoboticsResearch/
│
├── README.md                         ← This file
│
├── platform-research/
│   ├── lego-spike/                   ← Notes on current Spike program
│   └── lego-cs-ai/                   ← Notes on the new CS & AI curriculum
│
├── python-curriculum/
│   ├── graphical-programs/           ← Simple Python programs for scaffolding
│   └── progression-plan/             ← How to sequence Python topics for students
│
└── competition-prep/
    ├── challenge-analysis/           ← Analysis of competition tasks/requirements
    └── robot-code-concepts/          ← Python concepts needed for competition code
```

### Folder Descriptions

| Folder | Purpose |
|---|---|
| `platform-research/lego-spike/` | Document current program strengths, limitations, student experience, and teacher notes |
| `platform-research/lego-cs-ai/` | Research the new Lego CS & AI curriculum — scope, cost, hardware, software, and AI components |
| `python-curriculum/graphical-programs/` | Graphical Python programs (turtle, tkinter, pygame) serving as scaffolding lessons for new coders |
| `python-curriculum/progression-plan/` | A sequenced learning path from basic syntax through loops, functions, and classes |
| `competition-prep/challenge-analysis/` | Break down what each competition challenge requires technically and algorithmically |
| `competition-prep/robot-code-concepts/` | Map competition needs back to Python concepts students should learn |

---

## Immediate Next Step

The first priority is building **simple graphical Python programs** to serve as scaffolding. These programs should:

- Be visually engaging and interactive
- Teach one concept at a time (loops, conditionals, functions, coordinates, etc.)
- Parallel skills that appear in robotics competition code (movement, sensing, decision-making)
- Be runnable with standard Python — no complex setup for students or teachers

These will live in `python-curriculum/graphical-programs/`.
