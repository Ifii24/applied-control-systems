# Part 3 — LPV-MPC: UAV Drone (3D, Constrained)

The most advanced part. A quadrotor UAV is modelled with full nonlinear 6-degree-of-freedom dynamics and controlled using a dual-loop LPV-MPC architecture. Two versions: unconstrained and constrained attitude control.

---

## What this part covers

**Full nonlinear drone dynamics (6-DOF)**
The drone has 12 states: body-frame velocities `[u, v, w]`, angular rates `[p, q, r]`, inertial positions `[x, y, z]`, and Euler angles `[phi, theta, psi]`. Four inputs: total thrust `U1`, roll torque `U2`, pitch torque `U3`, yaw torque `U4`. The equations of motion include gyroscopic effects (`Jtp`), gravity, and optional aerodynamic drag.

**Dual-loop control architecture**
Two control loops run at different rates:

- **Outer loop (slow)** — position controller. Takes desired `X, Y, Z` position and computes the required thrust `U1` and reference attitude angles `Phi_ref`, `Theta_ref` using state feedback linearisation.
- **Inner loop (fast)** — LPV-MPC attitude controller. Runs `innerDyn_length` times per outer loop step. Tracks `Phi_ref`, `Theta_ref`, `Psi_ref` by computing optimal rotor torques `U2, U3, U4`.

**LPV — Linear Parameter Varying**
The drone's attitude dynamics are nonlinear. At each inner loop step, the model is linearised around the current state (`phi`, `theta`, `psi`, angular rates) to produce `A(t)` and `B(t)` matrices — these change at every timestep depending on the drone's attitude. The MPC then uses these time-varying linear matrices to predict future states.

**Two versions**
- `MAIN_lpv_mpc_drone` — unconstrained. MPC solved via direct matrix inversion: `du = -H^{-1} * f`
- `MAIN_lpv_mpc_drone_constraints` — constrained. Adds hard limits on attitude angles using QP: `du = quadprog(H, f, G, h)` or `solve_qp(H, f, G, h)`

**9 trajectories** available — 3D spirals, climbs, circles, figure-eights. Set `trajectory` in the support file.

**Optional drag force model** — set `drag_switch=1` to enable aerodynamic drag based on air density, cross-section area, and drag coefficients. Models real-world deceleration more accurately.

---

## Files

| File | Language | Description |
|------|----------|-------------|
| `python/MAIN_lpv_mpc_drone.py` | Python | Main loop — unconstrained version |
| `python/MAIN_lpv_mpc_drone_constraints.py` | Python | Main loop — constrained version |
| `python/support_lpv_mpc_drone.py` | Python | All support functions — unconstrained |
| `python/support_lpv_mpc_drone_constraints.py` | Python | All support functions — constrained |
| `matlab/MAIN_lpv_mpc_drone.m` | MATLAB | Main loop — unconstrained |
| `matlab/MAIN_lpv_mpc_drone_constraints.m` | MATLAB | Main loop — constrained |
| `matlab/LPV_cont_discrete.m` | MATLAB | Builds continuous and discrete LPV matrices at each step |
| `matlab/MPC_simplification.m` | MATLAB | Builds MPC cost matrices — unconstrained |
| `matlab/MPC_simplification_constraints.m` | MATLAB | Builds MPC cost matrices — with constraints |
| `matlab/nonlinear_drone_model.m` | MATLAB | Full 6-DOF nonlinear integration |
| `matlab/pos_controller.m` | MATLAB | Outer loop position controller |
| `matlab/trajectory_generator.m` | MATLAB | 3D reference trajectory generation |
| `matlab/initial_constants.m` | MATLAB | All drone constants (inertia, mass, rotor params) |

---

## How to run

**Python — unconstrained**
```bash
cd part3_mpc_drone/python
pip install numpy matplotlib
python MAIN_lpv_mpc_drone.py
```

**Python — constrained**
```bash
pip install numpy matplotlib qpsolvers[cvxopt]
python MAIN_lpv_mpc_drone_constraints.py
```

**MATLAB — unconstrained**
```matlab
% All .m files must be in the same folder or on path
run part3_mpc_drone/matlab/MAIN_lpv_mpc_drone.m
```

**MATLAB — constrained**
```matlab
run part3_mpc_drone/matlab/MAIN_lpv_mpc_drone_constraints.m
```

---

## Python libraries required

```bash
pip install numpy matplotlib qpsolvers[cvxopt]
```

| Library | Version | Purpose |
|---------|---------|---------|
| `numpy` | >= 1.20 | All matrix operations |
| `matplotlib` | >= 3.3 | 3D animation and plots |
| `mpl_toolkits` | (with matplotlib) | 3D axes for drone visualisation |
| `qpsolvers` | >= 1.9 | Constrained version only |
| `cvxopt` | >= 1.2 | Constrained version only |

---

## MATLAB toolboxes required

| Toolbox | Purpose |
|---------|---------|
| Optimization Toolbox | `quadprog` — constrained version only |

---

## Drone parameters (Astec Hummingbird)

| Parameter | Value | Description |
|-----------|-------|-------------|
| `m` | 0.698 kg | Mass |
| `Ix`, `Iy` | 0.0034 kg·m² | Roll and pitch inertia |
| `Iz` | 0.006 kg·m² | Yaw inertia |
| `Jtp` | 1.302e-6 kg·m² | Rotor gyroscopic inertia |
| `l` | 0.171 m | Arm length |
| `Ts` | 0.1 s | Inner loop sample time |
| `innerDyn_length` | 4 | Inner loop iterations per outer step |
| `hz` | 4 | MPC horizon |

---

## Key parameters to tune

In `support_lpv_mpc_drone.py` or `initial_constants.m`:

| Parameter | Default | Effect |
|-----------|---------|--------|
| `hz` | 4 | Prediction horizon |
| `Q` | diag(10,10,10) | Attitude tracking weight |
| `R` | diag(10,10,10) | Torque input penalty |
| `drag_switch` | 0 | 0 = no drag, 1 = aerodynamic drag enabled |
| `trajectory` | 1 | Reference trajectory (1–9) |
| `px`, `py`, `pz` | complex poles | Outer loop position controller poles |

---

## Architecture diagram

```
Reference trajectory (X,Y,Z)
        |
        v
  [Outer loop — slow]
  Position controller
  (state feedback linearisation)
        |
        |---> U1 (total thrust)
        |---> Phi_ref, Theta_ref
        |
        v
  [Inner loop — fast, runs 4x per outer step]
  LPV-MPC attitude controller
  (linearised at current state each step)
        |
        v
  U2 (roll), U3 (pitch), U4 (yaw)
        |
        v
  [Nonlinear 6-DOF drone model]
```
