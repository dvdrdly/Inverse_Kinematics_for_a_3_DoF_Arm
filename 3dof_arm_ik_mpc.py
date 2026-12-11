"""
3-DOF planar arm: Inverse Kinematics as a receding-horizon (MPC) problem.

Idea: instead of solving "find q such that FK(q) = target" in one shot,
we steer the arm toward the target over a short horizon of N steps,
apply only the FIRST control move, then re-solve from the new state.

Suggested library: CasADi (Opti stack + IPOPT)  ->  pip install casadi
Docs: https://web.casadi.org/docs/  (read the "Opti stack" section)
"""
import numpy as np
import matplotlib.pyplot as plt
import casadi as ca

# ---------------------------------------------------------------- parameters
L = np.array([300.0, 200.0, 100.0])   # link lengths
N = 10                                 # TODO: horizon length (try 5..20)
DT = 0.1                               # TODO: time step [s]
Q_MIN = None                           # TODO: joint lower limits [rad]
Q_MAX = None                           # TODO: joint upper limits [rad]
DQ_MAX = None                          # TODO: joint velocity limit [rad/s]
W_POS = None                           # TODO: weight on end-effector error
W_U = None                             # TODO: weight on control effort


# ---------------------------------------------------------------- kinematics
def forward_kinematics(q):
    """Return end-effector (x, y). Must work with numpy AND casadi symbols.
    TODO: sum of link vectors, using cumulative joint angles."""
    theta1=q[0]
    theta2=q[0]+q[1]
    theta3=q[0]+q[1]+q[2]

    if isinstance(q, (ca.SX, ca.MX, ca.DM)):
        x=L[0]*ca.cos(theta1)+L[1]*ca.cos(theta2)+L[2]*ca.cos(theta3)
        y=L[0]*ca.sin(theta1)+L[1]*ca.sin(theta2)+L[2]*ca.sin(theta3)
        return ca.vertcat(x,y)

    if isinstance(q(np.ndarray, list, tuple)):
        x=L[0]*ca.cos(theta1)+L[1]*ca.cos(theta2)+L[2]*ca.cos(theta3)
        y=L[0]*ca.sin(theta1)+L[1]*ca.sin(theta2)+L[2]*ca.sin(theta3)
        return np.array([x, y], dtype=float)

    raise NotImplementedError (f"Unsupported input type for forward_kinematics: {type(q)}")


def joint_positions(q):
    """Return 4 points (base, joint 2, joint 3, tip) for plotting.
    TODO: same idea as FK, but keep every partial sum."""
    raise NotImplementedError


# ---------------------------------------------------------------- MPC problem
def build_mpc():
    """Build the optimisation problem ONCE (parameters change, structure not).

    TODO:
      1. opti = ca.Opti()
      2. decision variables: Q (3 x N+1) states, U (3 x N) joint velocities
      3. parameters: q_init (3), target (2)   -> opti.parameter(...)
      4. dynamics constraint:  Q[:, k+1] == Q[:, k] + DT * U[:, k]
      5. initial constraint:   Q[:, 0] == q_init
      6. bounds: joint limits on Q, velocity limits on U
      7. cost: sum of W_POS * ||FK(Q[:, k]) - target||^2 + W_U * ||U[:, k]||^2
               (decide: stage cost only, or add a heavier terminal cost?)
      8. opti.solver('ipopt', {...options to silence output...})
    Return opti and the handles you need to set parameters / read results.
    """
    raise NotImplementedError


def mpc_step(problem, q_now, target):
    """Set parameters, (optionally warm-start), solve, return first control.
    TODO: opti.set_value(...), opti.solve(), return sol.value(U)[:, 0].
    Hint: warm-starting with the previous solution speeds things up."""
    raise NotImplementedError


# ---------------------------------------------------------------- closed loop
def run(q0, target, max_steps=100, tol=1.0):
    """Receding-horizon loop.
    TODO:
      - repeat: u = mpc_step(...); q = q + DT * u  (the 'real' plant)
      - store q history
      - stop when ||FK(q) - target|| < tol
    Return the history of q (and maybe of the error).
    """
    raise NotImplementedError


# ---------------------------------------------------------------- plotting
def plot(history, target):
    """TODO: draw the final arm pose, the target, and the tip trajectory.
    Optional: animate with matplotlib.animation.FuncAnimation."""
    raise NotImplementedError


if __name__ == "__main__":
    q_start = np.array([0.3, 0.3, 0.0])
    target = np.array([300.0, 300.0])
    # TODO: problem = build_mpc(); history = run(q_start, target); plot(...)
    # TODO: print final joint angles in degrees and the FK error