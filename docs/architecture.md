# System Architecture

Detailed notes on the three-layer architecture of the Cartesian impedance control system.

## Layer Overview

```
┌─────────────────────────────────────────────────────────────────┐
│                    Operator Interface Layer                       │
│                                                                   │
│   ┌──────────────┐  ┌───────────────────┐  ┌─────────────────┐  │
│   │ Mode selection│  │ Recording & replay│  │Runtime parameters│  │
│   │ (hand-guide / │  │ Initiate record / │  │ Adjust at runtime│  │
│   │  impedance)   │  │ replay            │  │ (stiffness, etc) │  │
│   └──────────────┘  └───────────────────┘  └─────────────────┘  │
│                                                                   │
│         Non-real-time ROS2 nodes · waypoint management · logging  │
└──────────────────────────┬──────────────────────────────────────┘
                           │ well-defined interfaces
┌──────────────────────────▼──────────────────────────────────────┐
│                       Control Layer                               │
│                                                                   │
│   ┌──────────────┐  ┌──────────────────────┐  ┌──────────────┐  │
│   │  Forward     │  │ Cartesian Impedance  │  │  Hand-Guiding│  │
│   │  Kinematics  │  │ Controller           │  │  Module      │  │
│   │  (DH params) │  │ (stiffness + damping)│  │  (zero Ks)   │  │
│   └──────┬───────┘  └──────────┬───────────┘  └──────┬───────┘  │
│          └─────────────────────▼──────────────────────┘          │
│                    Impedance control law evaluation               │
│                       (joint torque commands)                     │
│                                                                   │
│             Real-time control loop — 1 kHz (libfranka)           │
└──────────────────────────┬──────────────────────────────────────┘
         ↓ joint torques   │   ↑ joint configuration
┌──────────────────────────▼──────────────────────────────────────┐
│                  Hardware Interface Layer                          │
│                                                                   │
│   ┌──────────────────────┐   ┌──────────────────────────────┐   │
│   │  ros2_control        │   │  Real-time communication     │   │
│   │  Joint state &       │◄──►  Franka Control Interface    │   │
│   │  torque command APIs │   │  (libfranka, Ethernet)       │   │
│   └──────────────────────┘   └──────────────────────────────┘   │
│                                                                   │
│              Panda arm — 7-DOF collaborative robot                │
└─────────────────────────────────────────────────────────────────┘
```

---

## Layer 1 — Hardware Interface

**Responsibility:** All direct communication with the Panda arm hardware.

- Built on **libfranka** over a dedicated Ethernet link to the Franka Control Interface (FCI).
- Reads the full robot state every 1 ms: `q`, `q̇`, joint torques, and Cartesian end-effector pose.
- Writes commanded joint torques `τ_cmd` back to hardware.
- Exposes robot state and torque channels upward via **ros2_control** hardware abstraction.
- Contains **no logic** beyond state reading, torque writing, and type translation. Any computation here risks a 1 ms deadline overrun, which the FCI treats as a safety error.

---

## Layer 2 — Control Layer

**Responsibility:** All real-time control computations, operating within the same 1 kHz loop.

Two mutually exclusive modules:

### Cartesian Impedance Controller

At each control cycle:

1. Reads `q`, `q̇` from hardware interface.
2. Evaluates forward kinematics (Denavit–Hartenberg):
   ```
   T(q) = T₁(q₁) · T₂(q₂) · ... · T₇(q₇)  ∈ SE(3)
   ```
3. Computes 6D Cartesian error `e = [eₚ; eₒ]`:
   - Position: `eₚ = p_d − p`
   - Orientation: rotation-matrix vee operator (avoids Euler singularities)
4. Generates restoring wrench `F = Ks·e − D·ẋ`
5. Maps to joint torques via Jacobian transpose: `τ_imp = J(q)ᵀ · F`
6. Adds gravity + Coriolis compensation: `τ_cmd = τ_imp + g(q) + C(q,q̇)·q̇`

### Hand-Guiding Module

Sets `Ks = 0` → impedance law produces no restoring wrench. Net torque:
```
τ_guide = g(q) + C(q,q̇)·q̇
```
The arm is fully back-drivable. libfranka adds gravity and Coriolis automatically when a zero torque command is returned, implementing this directly.

**Bumpless transition:** When switching from hand-guiding to impedance control, the reference pose `(p_d, R_d)` is initialised to the current end-effector pose at startup, preventing any step in the error signal.

---

## Layer 3 — Operator Interface Layer

**Responsibility:** All non-real-time operator interactions.

- **Keyboard handler:** Runs in a dedicated thread concurrent with the real-time loop. Handles waypoint saving (`s`), replay trigger (`Enter`), gripper control (`↑`/`↓`), and termination (`q`). Uses raw terminal mode (`setRawMode`) to decode single keystrokes and 3-byte arrow key escape sequences without blocking.
- **Waypoint management:** Maintains the sequence `W = {(pₖ, Rₖ, tₖ)}ₖ`. On replay, streams reference poses with linear interpolation in position and SLERP in orientation.
- **GA pipeline:** In optimisation mode, manages the full evolutionary loop — population initialisation, fitness evaluation (one complete trajectory execution per candidate), selection, crossover, mutation, and logging.

---

## Real-Time vs Non-Real-Time Separation

| Task | Layer | Real-Time? |
|---|---|---|
| Joint torque computation | Control | ✓ (1 kHz, libfranka) |
| Forward kinematics | Control | ✓ |
| Jacobian evaluation | Control | ✓ |
| Gravity / Coriolis compensation | Control | ✓ |
| Keyboard input handling | Operator interface | ✗ (dedicated thread) |
| Waypoint interpolation | Operator interface | ✗ |
| Motion planning (MoveIt 2) | Operator interface | ✗ |
| GA evolutionary loop | Operator interface | ✗ |
| CSV logging | Operator interface | ✗ |

This strict separation ensures the FCI 1 ms deadline is never at risk from non-deterministic operations such as file I/O, terminal input, or motion planning.

---

## Safety Architecture (GA Tuner)

Three independent runtime safety checks run inside the 1 kHz callback during GA trials:

| Check | Condition | Active from |
|---|---|---|
| Torque norm | `‖τ_cmd‖ > 50 Nm` | Tick 0 |
| Position error growth | `‖error‖ > ‖error₀‖ + 0.55 m` | Tick 1500 (1.5 s grace) |
| Oscillation detection | `zero_crossings > 20` (above 2 mm deadband) | Tick 1500 (1.5 s grace) |

Any violation sets `safety_abort` and returns `MotionFinished` immediately, assigning the candidate a penalty fitness of `10⁹` so it is never reproduced by the GA.
