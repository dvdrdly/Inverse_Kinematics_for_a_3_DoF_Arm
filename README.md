# 3-DOF Planar Arm: Inverse Kinematics with MPC

Inverse kinematics (IK) for a 3-link planar robot arm, solved as a
**receding-horizon (MPC) optimisation problem** with CasADi and IPOPT.
Instead of finding the joint angles in one shot, the controller steers the arm
toward the target over a short prediction horizon, applies only the first
control move, and re-solves from the new state.

## How it works

- **State:** joint angles `q = [θ1, θ2, θ3]`
- **Control:** joint velocities `u`
- **Model:** `q[k+1] = q[k] + dt · u[k]` (forward Euler)
- **Forward kinematics:** `p(q) = Σ Lᵢ · [cos(θ1+…+θᵢ), sin(θ1+…+θᵢ)]`
- **Optimisation problem (solved at every step):**

  minimise  Σₖ W_pos · ‖p(q[k]) − target‖² + W_u · ‖u[k]‖²  +  W_pos · ‖p(q[N]) − target‖²

  subject to
  - the model equations,
  - `q[0] = q_now`,
  - joint limits `Q_MIN ≤ q ≤ Q_MAX`,
  - velocity limits `|u| ≤ DQ_MAX`,
  - acceleration limit `|u[k+1] − u[k]| ≤ DU_MAX` (smooth motion).

- **Warm start:** the previous solution, shifted by one step, is used as the
  initial guess for the next solve, which speeds up convergence.

The arm has 3 joints but the task has only 2 coordinates (x, y), so the
problem is redundant: many poses reach the same point, and the cost function
chooses among them.

## Project structure

```
.
├── 3dof_arm_ik_mpc.py   # main script
├── requirements.txt
└── README.md
```

## Installation

Python 3.9 to 3.12 is the safest range for CasADi wheels.

```bash
# 1. create a virtual environment (required on Debian/Ubuntu, PEP 668)
python3 -m venv .venv

# 2. activate it
source .venv/bin/activate        # Linux / macOS
.venv\Scripts\activate           # Windows

# 3. install dependencies
python -m pip install -r requirements.txt
```

On Debian/Ubuntu you may first need `sudo apt install python3-venv`, and
`sudo apt install python3-tk` if Matplotlib has no GUI backend.

## Running

Activate the environment in every new terminal, then:

```bash
python 3dof_arm_ik_mpc.py
```

What you get:

- the final joint angles (degrees) printed in the terminal,
- **Window 1: animation** of the arm moving to the target, with the tip
  trajectory, the reach circle, and a live step / time counter,
- **Window 2: joint angles and control inputs** over the MPC steps, with the
  joint and velocity limits drawn as dotted lines.

`plot()` (static final pose and trajectory) is also available. Call it from the
main block if you want it.

## Configuration

Parameters are defined at the top of `3dof_arm_ik_mpc.py`:

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `L` | `[300, 200, 100]` | link lengths |
| `N` | `10` | prediction horizon (steps) |
| `DT` | `0.05` | time step in seconds |
| `Q_MIN`, `Q_MAX` | `0`, `π` | joint limits in rad (applied to all joints) |
| `DQ_MAX` | `1.0` | joint velocity limit (rad/s) |
| `DU_MAX` | `0.1` | max velocity change between two steps |
| `W_POS` | `2.0` | weight on end-effector error |
| `W_U` | `0.5` | weight on control effort |

The `run()` function takes `max_steps` (default 500) and `tol` (default 0.01,
the stop threshold on the tip error, in the same unit as `L`).

## Troubleshooting

- **`ModuleNotFoundError: casadi`**: the virtual environment is not active, or
  the requirements were not installed into it.
- **`externally-managed-environment`**: use a virtual environment (see
  Installation), not `--break-system-packages`.
- **No plot window / backend errors**: install a GUI backend (for example
  `python3-tk`), or save figures with `plt.savefig(...)`.
- **Arm stops short of the target or the solver fails**: check that the target
  is inside the reachable workspace (radius `sum(L)`) and the joint limits,
  that the start pose is inside the limits, and the balance of `W_POS` versus
  `W_U`. The position error is in the hundreds, so a large `W_U` can dominate.
- **Window positioning errors**: `set_window_position` depends on the
  Matplotlib backend. Remove those calls if your backend does not support them.

## References

- Lynch & Park, *Modern Robotics* (chapter 6, numerical inverse kinematics)
- Siciliano et al., *Robotics: Modelling, Planning and Control* (chapter 3)
- Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods*
- Rawlings & Mayne, *Model Predictive Control: Theory, Computation, and Design*
- CasADi documentation: https://web.casadi.org/docs/