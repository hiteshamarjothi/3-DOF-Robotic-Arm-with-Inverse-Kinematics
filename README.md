# 3-DOF Robotic Arm — Analytical Inverse Kinematics

Arduino-based spatial manipulator with ground-up IK derivation and browser control interface.

---

## Overview

A 3-degree-of-freedom robotic arm built from scratch, capable of reaching any user-defined point in 3D space. Rather than assembling a kit or using a pre-built IK library, the inverse kinematics were derived analytically from first principles and implemented in C++ on an Arduino Uno. A companion browser interface sends target coordinates to the arm in real time and rejects out-of-workspace targets before any commands are issued.

Motivated by developments in humanoid robotics and loco-manipulation, the goal was to understand how abstract mathematical intent gets converted into reliable physical motion — from the geometry of joint-space solutions down to PWM pulse timing and decoupling capacitors.

---

## Kinematic Configuration

| DOF | Joint | Actuator | Range |
|-----|-------|----------|-------|
| 1 | Base rotation | DC motor (open-loop) | ~270° (software-constrained) |
| 2 | Shoulder | 9g servo | 180° |
| 3 | Elbow | 9g servo | 180° |

Arm segment lengths:
- L1 (upper arm) = 10.5 cm
- L2 (lower arm) = 9.0 cm
- Max theoretical reach = ~19.5 cm

---

## Inverse Kinematics

Target coordinates (x, y, z) in centimetres are resolved into three motor commands in two stages.

### Stage 1 — Base rotation

The base angle points the arm toward the target in the horizontal plane, and the horizontal reach r reduces the 3D problem to a 2D planar subproblem:

    theta_base = atan2(y, x)
    r          = sqrt(x^2 + y^2)

### Stage 2 — Planar IK (shoulder + elbow)

With the arm projected into the vertical plane at angle theta_base, the elbow angle is solved using the law of cosines. The negative root selects the elbow-up configuration:

    D            = (r^2 + z^2 - L1^2 - L2^2) / (2 * L1 * L2)
    theta_elbow  = atan2(-sqrt(1 - D^2), D)
    theta_shoulder = atan2(z, r) - atan2(L2 * sin(theta_elbow), L1 + L2 * cos(theta_elbow))

Both angles are mapped to physical servo ranges through experimentally determined calibration offsets. Singularities at the workspace boundary and out-of-range targets are caught explicitly in both firmware and the browser interface.

---

## Hardware & Electronics

- Controller: Arduino Uno — generates PWM signals for both servos and interfaces with an L293DNE H-bridge for DC motor control
- Power: DC motor powered from an external 9V battery through the H-bridge motor supply pin; servos run on Arduino 5V. A 100uF decoupling capacitor on the rail reduces high-frequency noise.
- Structure: Cardboard plate sections with a centre extrusion housing the DC motor vertically (rapid-prototype build)
- Base timing: Open-loop timed control calibrated at 1.10 ms per degree; a kickstart burst overcomes static friction before each move

---

## Performance

| Axis | Metric | Value |
|------|--------|-------|
| Shoulder + elbow | Joint repeatability | ~1-2 deg |
| Planar (x, y, z) | End-effector error | ~3-5 mm |
| Base rotation | Angular error | ~10-15 deg (open-loop) |

---

## Repository Structure

    robotic-arm/
    ├── firmware/
    │   ├── arm_control.ino       # main sketch + IK solver
    │   └── calibration.h         # servo offsets, motor timing constants
    ├── interface/
    │   └── index.html            # browser control UI + workspace visualizer
    └── docs/
        └── ik_derivation.md      # full geometric derivation walkthrough

---

## Usage

1. Upload firmware/arm_control.ino to an Arduino Uno via the Arduino IDE.
2. Open interface/index.html in a browser and connect to the correct serial port.
3. Enter a target position (x, y, z) in centimetres and send. The interface validates the target against the reachable workspace before issuing any serial commands.

    // IK function signature
    void moveToTarget(float x, float y, float z);

    // Example: move end-effector to (8.0, 5.0, 6.0) cm
    moveToTarget(8.0, 5.0, 6.0);

---

## Challenges & Solutions

Voltage brownouts — Running two servos and a DC motor from the Arduino 5V rail caused jitter and stalling. Fixed by separating power sources: DC motor through the H-bridge on an external 9V supply, servos on the Arduino rail, with a 100uF decoupling capacitor.

Open-loop base control — A standard DC motor has no positional feedback. Rather than adding an encoder, the motor behaviour was characterised empirically and constrained to a predictable range in software using timed open-loop control.

IK singularities — The IK solution breaks down near the workspace boundary and beyond maximum reach. These cases are caught in both the Arduino firmware and the browser UI, which rejects invalid targets before sending any commands.

---

## Known Limitations

| Status | Issue |
|--------|-------|
| Known | Base rotation error of ~10-15 deg due to open-loop DC motor control. Encoder or Hall-effect feedback would resolve this. |
| Known | Shoulder joint instability at low (near-horizontal) angles due to arm weight. A counterweight or higher-torque servo would improve this. |
| Resolved | Voltage brownouts on shared 5V rail — separated motor and servo power supplies. |
| Resolved | IK singularities at workspace boundary — handled in firmware and browser UI. |

---

## Skills & Tools

C / C++, Arduino IDE, Geometric Kinematics, Embedded Control, Electronics / Breadboarding, PWM, H-bridge Motor Driver