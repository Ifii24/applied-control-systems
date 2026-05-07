# Part 2 — Model Predictive Control: Autonomous Car (360° Tracking)

A fully general 2D MPC controller for an autonomous car. Unlike a basic lane-change controller at fixed speed, this version controls both longitudinal velocity and lateral position simultaneously, allowing the car to follow any 2D trajectory including circles, figure-eights, and S-curves.

---

## What this part covers

**From PID to MPC**
PID reacts to the current error. MPC looks ahead — it predicts where the system will be over a future horizon of `hz` steps, then solves an optimisation problem to find the sequence of inputs that minimises a cost function over that horizon. Only the first input is applied; the process repeats at the next timestep. This is called the receding horizon principle.

**Full vehicle model (bicycle model)**
The car is modelled with 6 states: longitudinal velocity `x_dot`, lateral velocity `y_dot`, yaw angle `psi`, yaw rate `psi_dot`, X position, Y position. Two inputs: steering angle `delta` and longitudinal force `a`. The model is nonlinear and linearised at each step (LPV — Linear Parameter Varying).

**Constrained QP at every timestep**
At each step the MPC problem is cast as a quadratic programme:
```
minimise:   (1/2) * du^T * H * du + f^T * du
subject to: G * du <= h
```
Where `H` is the cost Hessian, `f` is the linear cost term, and `G`, `h` encode the constraints — limits on steering rate, acceleration rate, maximum speed, maximum lateral velocity, and maximum steering angle. This is solved using `qpsolvers` (Python) or `quadprog` (MATLAB).

**State-dependent constraints**
The constraint bounds (`a_max`, `y_dot_max`) are computed from the current predicted state at each horizon step — they tighten or relax depending on where the car is and how fast it is going.

**3 trajectories available** — set `trajectory` in the support file:
- `1` — straight lane reference
- `2` — tanh lane change
- `3` — general 2D curve (default, most interesting)

---

## Files

| File | Language | Description |
|------|----------|-------------|
| `python/MAIN_mpc_car_360.py` | Python | Main simulation loop |
| `python/support_mpc_car_360.py` | Python | Vehicle model, trajectory, MPC matrices, constraint builder |
| `python/MAIN_mpc_car_360_bonus_trajectory.py` | Python | Bonus trajectory variant |
| `python/support_mpc_car_360_bonus_trajectory.py` | Python | Support for bonus trajectory |
| `matlab/MAIN_mpc_car_360.m` | MATLAB | Main simulation loop |
| `matlab/MAIN_mpc_car_lateral.m` | MATLAB | Simpler Course 1 lateral-only version (reference) |
| `matlab/augmented_matrices.m` | MATLAB | Augmented state-space construction |
| `matlab/mpc_simplification.m` | MATLAB | MPC cost matrix builder with constraints |
| `matlab/state_space.m` | MATLAB | LPV state-space matrices at current operating point |
| `matlab/trajectory_generator.m` | MATLAB | Reference trajectory generation |
| `matlab/open_loop_new_states.m` | MATLAB | Nonlinear model integration |
| `matlab/initial_constants.m` | MATLAB | All system constants |

---

## How to run

**Python**
```bash
cd part2_mpc_car/python
pip install numpy matplotlib qpsolvers[cvxopt]
python MAIN_mpc_car_360.py
```

**MATLAB**
```matlab
% Make sure all .m files are in the same folder or on the path
run part2_mpc_car/matlab/MAIN_mpc_car_360.m
```
MATLAB uses `quadprog` (Optimization Toolbox) for the constrained QP.

---

## Python libraries required

```bash
pip install numpy matplotlib qpsolvers[cvxopt]
```

| Library | Version | Purpose |
|---------|---------|---------|
| `numpy` | >= 1.20 | Matrix operations, state-space math |
| `matplotlib` | >= 3.3 | Animation and plotting |
| `qpsolvers` | >= 1.9 | Constrained QP solver interface |
| `cvxopt` | >= 1.2 | QP backend (installed via `qpsolvers[cvxopt]`) |

---

## MATLAB toolboxes required

| Toolbox | Purpose |
|---------|---------|
| Optimization Toolbox | `quadprog` for constrained QP |

---

## Key parameters to tune

In `support_mpc_car_360.py` or `initial_constants.m`:

| Parameter | Default | Effect |
|-----------|---------|--------|
| `hz` | 10 | Prediction horizon. Longer = smoother but slower |
| `Q` | diag(100,20000,1000,1000) | Output tracking weights |
| `R` | diag(100,1) | Input penalty (steering, acceleration) |
| `trajectory` | 3 | Which reference trajectory to follow |
| `Ts` | 0.02 | Sample time [s] |

---

## Note on `quadprog` vs `qpsolvers`

Both solve the same problem. Key differences:
- `quadprog` returns a **column** vector; `qpsolvers` returns a **row** vector
- `quadprog` accepts both row and column inputs; `qpsolvers` requires row vectors
- In MATLAB all numbers are doubles by default; in Python ensure inputs are `float` not `int`

```python
# Python - must be float
du = solve_qp(Hdb, ft, G, ht, solver="cvxopt")  # row vector output

# MATLAB - flexible
du = quadprog(Hdb, ft, G, ht)  % column vector output
```
