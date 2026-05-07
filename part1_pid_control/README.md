# Part 1 — P and PID Control

The foundation of feedback control. You model two physical systems from first principles, derive their equations of motion, and implement proportional and PID controllers to drive them to a desired state.

---

## What this part covers

**Proportional (P) controller — water tanks**
Three water tanks each need to reach a target volume. A proportional controller computes a mass flow rate proportional to the error between the current and reference volume. Tanks 1 and 2 have piecewise step references that change over time. Tank 3 tracks a sinusoidal reference. Numerical integration (trapezoidal rule) propagates the system forward in time.

**PID controller — magnetic train**
A magnetic train on an inclined rail must catch randomly falling cubes. The train's position is controlled by a PID controller that computes a force based on the horizontal error (P), its rate of change (D), and its accumulated history (I). The simulation runs for multiple trials — the cube drops in a new position each time, and the train must reach it before it hits the ground. The train carries the momentum from one trial into the next.

---

## Key concepts

- Mathematical modelling of physical systems (tanks, rigid bodies on inclined planes)
- Proportional control — intuition and tuning
- Derivative control — damping oscillations and overshoot
- Integral control — eliminating steady-state error
- Numerical integration — trapezoidal rule for propagating system states
- Trapezoidal rule: `x[i] = x[i-1] + (f[i-1] + f[i]) / 2 * dt`

---

## Files

| File | Language | Description |
|------|----------|-------------|
| `python/water_tanks_p_controller.py` | Python | P controller on 3 water tanks with animated visualisation |
| `python/pid_magnetic_train.py` | Python | PID controller on magnetic train catching falling cubes |
| `matlab/water_tanks_p_controller.m` | MATLAB | Same water tanks simulation in MATLAB |
| `matlab/pid_magnetic_train.m` | MATLAB | Same PID train simulation in MATLAB |

---

## How to run

**Python**
```bash
cd part1_pid_control/python
python water_tanks_p_controller.py
python pid_magnetic_train.py
```

**MATLAB**
```matlab
run part1_pid_control/matlab/water_tanks_p_controller.m
run part1_pid_control/matlab/pid_magnetic_train.m
```

---

## Python libraries required

```bash
pip install numpy matplotlib
```

| Library | Version | Purpose |
|---------|---------|---------|
| `numpy` | >= 1.20 | Array operations, numerical integration |
| `matplotlib` | >= 3.3 | Plotting and animation |

---

## Parameters to tune

**Water tanks** — in `water_tanks_p_controller.py` or `.m`:
- `Kp1`, `Kp2`, `Kp3` — proportional gains for each tank. Increase to speed up convergence, decrease to reduce overshoot.

**PID train** — in `pid_magnetic_train.py` or `.m`:
- `K_p` — proportional gain. Controls how hard the train reacts to position error.
- `K_d` — derivative gain. Damps oscillations.
- `K_i` — integral gain. Eliminates steady-state offset.
- `incl_angle` — inclination of the rail (keep between 0 and π/6).
- `trials` — number of cube drops to simulate.

---

## Notes

- Python version includes live animation (`matplotlib.animation`). MATLAB version shows static final plots.
- The PID train carries velocity from one trial into the next — the train does not reset to its starting position between trials.
