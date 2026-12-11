import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import casadi as ca

# ---------------------------------------------------------------- parameters
L = np.array([300.0, 200.0, 100.0])    # link lengths
N = 10                                 # horizon length (try 5..20)
DT = 0.05                              # time step [s]
Q_MIN = 0                              # joint lower limits [rad]
Q_MAX = ca.pi                          # joint upper limits [rad]
DQ_MAX = 1.0                           # joint velocity limit [rad/s]
W_POS = 2.0                            # weight on end-effector error
W_U = 0.5                              # weight on control effort
DU_MAX = 0.1                           # Maximum velocity change per step


# ---------------------------------------------------------------- kinematics
def forward_kinematics(q):
    """Return end-effector (x, y). Must work with numpy AND casadi symbols."""
    
    theta1=q[0]
    theta2=q[0]+q[1]
    theta3=q[0]+q[1]+q[2]

    if isinstance(q, (ca.SX, ca.MX, ca.DM)):
        x=L[0]*ca.cos(theta1)+L[1]*ca.cos(theta2)+L[2]*ca.cos(theta3)
        y=L[0]*ca.sin(theta1)+L[1]*ca.sin(theta2)+L[2]*ca.sin(theta3)
        return ca.vertcat(x,y)

    if isinstance(q,(np.ndarray, list, tuple)):
        x=L[0]*ca.cos(theta1)+L[1]*ca.cos(theta2)+L[2]*ca.cos(theta3)
        y=L[0]*ca.sin(theta1)+L[1]*ca.sin(theta2)+L[2]*ca.sin(theta3)
        return np.array([x, y], dtype=float)

    raise NotImplementedError (f"Unsupported input type for forward_kinematics: {type(q)}")


def joint_positions(q):
    """Return 4 points (base, joint 2, joint 3, tip) for plotting."""
    if not isinstance(q, (np.ndarray, list, tuple)):
        raise NotImplementedError (f"Unsupported input type for plotting: {type(q)}")

    theta1=q[0]
    theta2=q[0]+q[1]
    theta3=q[0]+q[1]+q[2]

    #define coordinates
    base = np.array([0.0, 0.0])
    joint2 = base + np.array([L[0] * np.cos(theta1), L[0] * np.sin(theta1)])
    joint3 = joint2 + np.array([L[1] * np.cos(theta2), L[1] * np.sin(theta2)])
    tip = joint3 + np.array([L[2] * np.cos(theta3), L[2] * np.sin(theta3)])

    return base, joint2, joint3, tip


# ---------------------------------------------------------------- MPC problem

def build_mpc():
    """Build the optimisation problem ONCE (parameters change, structure not).
    """
    if N <= 0 or DT <= 0:
        raise NotImplementedError("Only positive horizon lengths and time steps are supported.")
    
    opti = ca.Opti()

    #Define variables and parameters for the MPC predictor
    Q= opti.variable(3,N+1)
    U= opti.variable(3,N)
    q_init=opti.parameter(3)
    target=opti.parameter(2)

    #Optimization problem
    cost=0
    opti.subject_to(Q[:,0]==q_init) #initial state constraint

    for k in range(N):
        pos_error= forward_kinematics(Q[:,k])-target
        u_k = U[:,k]

        cost+= W_POS*ca.sumsqr(pos_error)+W_U *ca.sumsqr(u_k)

        #Dynamic constraint - Forward Euler dynamics
        opti.subject_to(Q[:,k+1]==Q[:,k] + DT* U[:,k])

        # Acceleration limit constraint
        if k < N - 1:
            opti.subject_to(opti.bounded(-DU_MAX, U[:, k + 1] - U[:, k], DU_MAX))

    #Adding the last step as a final mismatch in the position
    terminal_error= forward_kinematics(Q[:,N]) - target
    cost+=W_POS*ca.sumsqr(terminal_error)

    #Run minimizer function
    opti.minimize(cost)
    
    #Joint constraints
    opti.subject_to(opti.bounded(Q_MIN, Q, Q_MAX))
    opti.subject_to(opti.bounded(-DQ_MAX, U, DQ_MAX))

    opti.solver("ipopt", {"print_time": False}, {"print_level":0, "sb": "yes"})

    return {
        "opti": opti,
        "Q": Q,
        "U": U,
        "q_init": q_init,
        "target": target,
    }

def mpc_step(problem, q_now, target):
    """Set parameters, (optionally warm-start), solve, return first control."""
    if not isinstance(problem, dict) or "opti" not in problem:
        raise NotImplementedError("Only dict-based problem handles from build_mpc() are supported.")
    
    opti=problem["opti"]
    Q=problem["Q"]
    U=problem["U"]

    #Update runtime parameter values
    opti.set_value(problem["q_init"],q_now)
    opti.set_value(problem["target"],target)

    #Differ the solution that needs to be made on the first step and on the rest (warm start or cold start initial value)
    if "Q_prev" in problem:
        opti.set_initial(Q, problem["Q_prev"])
        opti.set_initial(U, problem["U_prev"])
    else:
        opti.set_initial(Q, np.tile(np.reshape(q_now, (3,1)),(1,N+1)))
        opti.set_initial(U,0.0)

    #Run optimization solver
    try:
        sol=opti.solve()
    except RuntimeError as err:
        raise NotImplementedError ("Infeasible fallback / slack relaxation is not implemented yet.") from err

    # Cache shifted trajectories for the next MPC step's warm-start
    Q_sol = sol.value(Q)
    U_sol = sol.value(U)
    problem["Q_prev"] = np.hstack([Q_sol[:, 1:], Q_sol[:, -1:]])
    problem["U_prev"] = np.hstack([U_sol[:, 1:], np.zeros((3, 1))])

    #return only the first control action
    return U_sol[:,0]

# ---------------------------------------------------------------- closed loop

def run(q0, target, max_steps=500, tol=1.0e-2):
    """Receding-horizon loop."""

    problem=build_mpc()
    q=np.array(q0, dtype=float)
    history=[q.copy()]
    controls=[]
    errors = [np.linalg.norm(forward_kinematics(q)-target)]

    for _ in range(max_steps):
        if errors[-1]<tol:
            break
        u = mpc_step(problem, q, target)
        q = q +DT*u
        history.append(q.copy())
        controls.append(u.copy())
        errors.append(np.linalg.norm(forward_kinematics(q)-target))

    return np.array(history),np.array(controls), np.array(errors)

# ---------------------------------------------------------------- plotting

def plot(history, target):
    """Draw the final arm pose, the target, and the tip trajectory."""
    #Check the shape of the array
    history = np.asarray(history)
    if history.ndim != 2 or history.shape[1] != 3:
        raise NotImplementedError(f"Expected history of shape (T, 3), got {history.shape}")

    #Compute tip trajectory across all time steps
    tip_traj=np.array([joint_positions(q)[-1] for q in history])

    #Compute all 4 link points for the final pose
    final_pts= np.array(joint_positions(history[-1]))

    fig, ax = plt.subplots(figsize=(6,6))
    fig.canvas.manager.set_window_title("Arm Final Trajectory")

    #Plot workspace out reach circle for reference
    max_reach = np.sum(L)
    reach_circle = plt.Circle((0,0), max_reach, color="red", fill= False, linestyle=":", alpha=0.5)
    ax.add_patch(reach_circle)

    #Plot tip trajectory and start marker
    ax.plot(tip_traj[:, 0], tip_traj[:, 1], "--", color="tab:blue", linewidth=1.5, label="Tip trajectory")
    ax.plot(tip_traj[0, 0], tip_traj[0, 1], "o", color="tab:blue", markersize=5, label="Start tip")


    # Plot final arm pose (links + joints)
    ax.plot(final_pts[:, 0], final_pts[:, 1], "-o", color="black", linewidth=3, markersize=7,
            markerfacecolor="white", label="Final arm pose")
    ax.plot(0, 0, "s", color="black", markersize=9, label="Base")

    # Plot target
    ax.plot(target[0], target[1], "*", color="tab:red", markersize=14, label="Target")

    #Plot settings
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-max_reach * 1.1, max_reach * 1.1)
    ax.set_ylim(-max_reach * 1.1, max_reach * 1.1)
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_title("3-Link Planar Arm Trajectory")
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend(loc="upper right")
    plt.tight_layout()
    plt.show()

def plot_animated(history, target, dt=DT, show=True):
    """Animate the arm moving along history toward target."""

    #Check the shape of the array
    history = np.asarray(history)
    if history.ndim != 2 or history.shape[1] != 3:
        raise NotImplementedError(f"Expected history of shape (T, 3), got {history.shape}")

    # Precompute all 4 link points for every step and extract tip trajectory
    all_poses = [np.array(joint_positions(q)) for q in history]
    tip_traj = np.array([pts[-1] for pts in all_poses])
    max_reach = np.sum(L)

    fig, ax = plt.subplots(figsize=(6, 4.3))
    fig.canvas.manager.set_window_title("3-Link Arm MPC Animation")
    set_window_position(fig, x=100, y=30)

    # Plot workspace outer reach circle for reference
    ax.add_patch(plt.Circle((0, 0), max_reach, color="red", fill=False, linestyle=":", alpha=0.5))

    # Plot target and start marker
    ax.plot(target[0], target[1], "*", color="tab:purple", markersize=14, label="Target")
    ax.plot(tip_traj[0, 0], tip_traj[0, 1], "o", color="tab:blue", markersize=5, label="Start tip")

    # Initialize empty line artists for trajectory and arm links
    traj_line, = ax.plot([], [], "--", color="tab:blue", linewidth=1.5, label="Tip trajectory")
    arm_line, = ax.plot([], [], "-o", color="black", linewidth=3, markersize=7,
                        markerfacecolor="white", label="Arm")
    ax.plot(0, 0, "s", color="black", markersize=9, label="Base")

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-max_reach * 1.1, max_reach * 1.1)
    ax.set_ylim(-max_reach * 1.1, max_reach * 1.1)
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend(loc="lower left")

    #Update the title in the simulation
    info_text = ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top", fontsize=10,
                    bbox=dict(boxstyle="round", fc="white", alpha=0.85))

    # Update arm pose and trajectory path on each animation frame
    def update(frame):
        pts = all_poses[frame]
        arm_line.set_data(pts[:, 0], pts[:, 1])
        traj_line.set_data(tip_traj[:frame + 1, 0], tip_traj[:frame + 1, 1])
        info_text.set_text(f"Step {frame}/{len(history) - 1}  |  t = {frame * dt:.2f} s")
        return arm_line, traj_line, info_text

    # Create and display the animation (return reference to prevent garbage collection)
    anim = FuncAnimation(fig, update, frames=len(history), interval=dt * 1000, blit=True, repeat=False)
    plt.tight_layout()

    if show:
        plt.show()
    return anim

def plot_trajectories(history, controls, show=True):
    """Plot joint angles (q1, q2, q3) and control inputs (u1, u2, u3) over steps."""
    history = np.asarray(history)
    controls = np.asarray(controls)

    q_steps = np.arange(len(history))
    u_steps = np.arange(len(controls))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6, 4.3), sharex=True)
    fig.canvas.manager.set_window_title("Joint Angles & Control Inputs")
    set_window_position(fig, x=100, y=550)

    # Top subplot: joint angles q1, q2, q3
    colors = ["tab:blue", "tab:orange", "tab:green"]
    for i in range(3):
        ax1.plot(q_steps, history[:, i], color=colors[i], linewidth=2, label=f"$q_{i + 1}$")
    ax1.axhline(float(Q_MIN), color="red", linestyle=":", alpha=0.6, label="Joint limits")
    ax1.axhline(float(Q_MAX), color="red", linestyle=":", alpha=0.6)
    ax1.set_ylabel("Joint Angle [rad]")
    ax1.set_title("Joint Angles and Control Inputs Over MPC Steps")
    ax1.grid(True, linestyle="--", alpha=0.4)
    ax1.legend(loc="lower right", ncol=4)

    # Bottom subplot: control inputs u1, u2, u3
    if len(controls) > 0:
        for i in range(3):
            ax2.step(u_steps, controls[:, i], where="post", color=colors[i], linewidth=2, label=f"$u_{i + 1}$")
    ax2.axhline(-DQ_MAX, color="red", linestyle=":", alpha=0.6, label="Velocity limits")
    ax2.axhline(DQ_MAX, color="red", linestyle=":", alpha=0.6)
    ax2.set_xlabel("Step")
    ax2.set_ylabel("Joint Velocity u [rad/s]")
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc="lower right", ncol=4)

    plt.tight_layout()
    if show:
        plt.show()

def set_window_position (fig, x, y):
    mgr = fig.canvas.manager
    if mgr is None:
        return
    if hasattr(mgr.window, "move"):
        mgr.window.move(x,y)
    elif hasattr(mgr.window, "wm_geometry"):
        mgr.window.wm_geometry(f"+{x}+{y}")

if __name__ == "__main__":
    q_start = np.array([0.0, 0.0, 0.0])
    target = np.array([300.0, 300.0])
    history, controls, errors = run(q_start, target)
    print(f"All endpoints: ",np.degrees(history[-1]))
    anim = plot_animated(history, target, show=False)
    plot_trajectories(history, controls, show=False)
    plt.show()