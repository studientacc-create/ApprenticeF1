# Phase 2 — Task 3: Discrete PID Control & Live Tuning

## Overview

In task 1 we controlled a servo "open loop". In task 2 we learned to use sensors to get the servo's real position and speed. In this task we will learn about the real most important application of sensors: closed-loop control. Control is a rich theory in itself (you can even take it as a specialization if you are in SKEE), so for this task we will confine ourselves to the basics. Roughly speaking, closed-loop control systems are systems whose output is fed back into their input to allow them to regulate themselves. Almost every single mechanism you have seen (including your own body) utilizes feedback control in some way. A very fundamental type of controller that we use everywhere is the Proportional-Integral-Derivative (PID) controller, which is prized in robotics for its flexibility and robustness, i.e., it allows mechanisms to regulate their output against noise and other disturbances. The disadvantage with PID controllers is that they have to be tuned, usually by hand.

For this task we will make our little arm plant more realistic by introducing *gravity*, which requires a constant torque to fight against. In practice, we can't rely on servos to produce a lot of torque, so we will switch the servo for a proper open-loop motor. Motors don't know what an angle is; you just command a certain amount of force (or *effort*) from them and they supply it. If we want to make them hold a certain angle and maintain it in the face of gravity, noise, and other disturbances, we need to use closed-loop control.

For this task, you will continue on top of your Task 2 fork (`git fetch upstream && git merge upstream/main`). You will:
1. Design and unit-test a pure-C **discrete PID controller** (`App/Modules/pid/`).
2. Add **live UART tuning** using `App/BSP/uart_rx.h` and a `cmd_parser` (If you have done P1 task 5 this shouldn't be too bad).
3. Tune the closed-loop arm by hand using **PlotJuggler** and `Tools/sim/scene_pid_arm.xml` to meet physical performance and safety requirements.

---

## Hardware / Peripheral Map

Keep separate hardware timers for PWM and QEI as per the STM's hardware constraints.

| Peripheral / Pin | Role |
|---|---|
| `TIM2` (`TIM_CHANNEL_1`) | Motor PWM |
| `TIM3` | Encoder |
| `USART1` | Sending and Receiving |
| `PC13` (`led_0`) / `PA1` (`led_1`) | Active / Fault indicator LEDs |
| `PB0` (`btn_0`) | Button input |
| `PB1` | Hardware limit switch at the orange `±75°` markers |

Run the new scene and live CLI:
```bash
python3 Tools/sim/mujoco_runner.py --scene Tools/sim/scene_pid_arm.xml --viewer viser --realtime
python3 Tools/sim/telemetry_bridge.py --fields target,angle,effort,p,i,d
python3 Tools/sim/cli.py
```
Inside `cli.py`, send live commands to your `USART1` RX task using `uart <line>`

---

## Task

You are expected to follow the software workflow practices from the first two tasks (that means opening issues, pushing frequently, making draft PRs, quality assurance, unit tests, etc.)

### 0. Research

Read about the basics of control theory and the PID controller. By the end you should have a good grasp on

- What control systems are and when and why we need them
- Terminology, like what is a controller, plant, gain, setpoint, saturation, overshoot, settle time, etc.
- The role of each of the PID gains
- How to tune each of the PID gains
- Potential dangers of each of the PID gains

### 1. PID Module (`App/Modules/pid/pid.h` & `pid.c`)
- **zero** HAL, FreeRTOS, QEI, or EMA headers
- **Separate your API cleanly:** keep tunable configuration (`PID_Config_t`) separate from runtime state (`PID_State_t`) — no magic coefficient arrays or pointer injections.
- Include:
  - **Output saturation** (`[-1.0, +1.0]` or configurable min/max).
  - No derivative kick when the target steps.
  - **Anti-windup**.
- **Good documentation**. Units, sign conventions, anti-windup behavior, and invalid-input handling in `pid.h`.

### 2. Live Command Parser & Thread-Safe Ownership
- Add a`cmd_parser` module supporting at least:
  - `kp <val>`, `ki <val>`, `kd <val>`
  - `t <deg>` (target angle)
  - `rate <deg_s>` (`0` = Raw Step mode for studying true step response, `> 0` = Profiled mode)
  - Reject invalid commands cleanly.
- Use the UART_ReceiveBytes function provided
- **Maintain strict ownership over all resources**

### 3. Closed-Loop Performance & Safety Targets
Tune your controller by hand in PlotJuggler (`target`, `angle`, `effort`, `p`, `i`, `d`):
1. **Stability & Accuracy:** Hold setpoints inside `[-60°, +60°]` (test `0°`, `+45°`, `-45°`) with **< 0.5° steady-state error** under gravity.
2. **Clean Step Response (`rate 0`, `0° -> +45°`):** Minimal overshoot (< 15%), settling time within ~1.0–1.5 s without sustained ringing or heavy D-term chatter. Robust against encoder noise.
3. **Disturbance & Windup Recovery:** Recover cleanly from `cli.py shove 30` and from saturated moves without massive integral-windup slingshots.
4. **Safety Preserved:** Tripping the `±75°` limit switch (`PB1`) must still retract/disable cleanly (`led_1` ON, motor safe) via single-owner signaling.

### Tuning Hints (If Something Looks Off in PlotJuggler)
- Effort cap is `±6 Nm`.
- *Arm flops over near `0°` or sags heavily at `+45°`:* Proportional stiffness is weaker than gravity torque.
- *Sustained ringing around the target:* Proportional gain is high relative to damping, or derivative action is too small.
- *High-frequency oscillation on `effort` and `d` even when nearly still:* Derivative is differentiating encoder noise (you already know how to deal with sensor noise right?)
- *Huge single-frame spike on `d` right when `t 45` is sent:* Derivative is acting on error (`target - angle`) instead of measurement (`-angle`).
- *Massive overshoot after hitting `±6 Nm` saturation or being held back:* `i` kept accumulating while `effort` was clamped; check your anti-windup logic.

---

## Testing, Git & CI Workflow

1. **Open an Issue** on your fork for Task 3 (`feat/pid-control` branch).
2. **Unit tests (`ctest` under ASan + UBSan):**
   - `tests/test_pid.c` (linking `app_pid`): `dt <= 0` safety, sign direction, **zero derivative kick on setpoint step**, output clamping, and **anti-windup recovery** under saturation.
   - `tests/test_cmd_parser.c` (linking `app_core`): valid `kp`/`ki`/`kd`/`t`/`rate` lines, partial/chunked framing if applicable, and invalid input rejection.
3. **Update `.github/workflows/ci.yml`:**
   - Ensure `ctest` runs your new unit tests and `sim-smoke` tests `Tools/sim/scene_pid_arm.xml` (Task 1's `check_task1.py` no longer applies since the arm now uses `Motor_SetEffort` in `E` mode. I have removed it).
4. **Open a Pull Request (`Fixes #N`)** including Your tuned `Kp`, `Ki`, `Kd`, and EMA settings + **PlotJuggler screenshots** showing a raw `0° -> +45°` step response (with `target`, `angle`, `effort`, `p`, `i`, `d`) and a `shove` recovery.