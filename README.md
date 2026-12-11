# 3-DOF Planar Arm: Inverse Kinematics with MPC

Inverse kinematics (IK) for a 3-link planar robot arm, solved as a
**receding-horizon (MPC) optimisation problem** with CasADi and IPOPT.
Instead of finding the joint angles in one shot, the controller steers the arm
toward the target over a short prediction horizon, applies only the first
control move, and re-solves from the new state.

## How it works

- **State:** joint angles `q = [θ1, θ2, θ3]`
- **Control:** joint velocities `u`
- **Model:** `q[k+1] = q[k] + dt · u[k]`
- **Forward kinematics:** `p(q) = Σ Lᵢ · [cos(θ1+…+θᵢ), sin(θ1+…+θᵢ)]`
- **Optimisation problem (every step):**

  minimise  Σ W_pos · ‖p(q[k]) − target‖² + W_u · ‖u[k]‖²

  subject to the model equations, `q[0] = q_now`, joint limits and velocity limits.

Because the arm has 3 joints but the task has only 2 coordinates (x, y), the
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

Python 3.9 or newer is recommended.

```bash
# 1. (optional but recommended) create a virtual environment
python -m venv .venv

# 2. activate it
source .venv/bin/activate        # Linux / macOS
.venv\Scripts\activate           # Windows (cmd / PowerShell)

# 3. install dependencies
pip install -r requirements.txt
```

## Running

```bash
python 3dof_arm_ik_mpc.py
```

Expected result: the final joint angles (in degrees) and the end-effector
error are printed in the terminal, and a Matplotlib window shows the arm, the
target and the tip trajectory.

## Configuration

Parameters are defined at the top of `3dof_arm_ik_mpc.py`:

| Parameter | Meaning |
|-----------|---------|
| `L` | link lengths |
| `N` | prediction horizon (steps) |
| `DT` | time step in seconds |
| `Q_MIN`, `Q_MAX` | joint limits (rad) |
| `DQ_MAX` | joint velocity limit (rad/s) |
| `W_POS`, `W_U` | cost weights for tracking error and control effort |

## Troubleshooting

- **`ModuleNotFoundError: casadi`**: the virtual environment is not active, or
  `pip install -r requirements.txt` was not run.
- **No plot window on a remote machine / WSL**: set a GUI backend, or save the
  figure with `plt.savefig("arm.png")`.
- **Solver fails or the arm does not move**: check that the target is inside
  the reachable workspace (radius `sum(L)`), that the limits are consistent
  with the start pose, and the scaling of `W_POS` versus `W_U`.

## References

- Lynch & Park, *Modern Robotics* (chapter 6, numerical inverse kinematics)
- Siciliano et al., *Robotics: Modelling, Planning and Control* (chapter 3)
- Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods*
- Rawlings & Mayne, *Model Predictive Control: Theory, Computation, and Design*
- CasADi documentation: https://web.casadi.org/docs/