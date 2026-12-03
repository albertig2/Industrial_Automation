import matplotlib.pyplot as plt
import numpy as np
import config
import robot_model
import safety

def sample_workspace(model, n=20000, seed=1):
    """Random joint angles within Q_MIN and Q_MAX. Returns tip positions and masks."""
    rng = np.random.default_rng(seed)
    reach = np.zeros((n, 3))
    safe = np.zeros(n, bool)
    task = np.zeros(n, bool)
    for k in range(n):
        q = config.Q_MIN + rng.random(6) * (config.Q_MAX - config.Q_MIN)
        P = robot_model.positions(model, np.radians(q))
        reach[k] = P[6]
        safe[k] = not safety.is_safe(P)      # is_safe returns a list of problems: empty = safe
        task[k] = safe[k] and safety.is_in_task_area(P)
    return reach, safe, task


def plot_workspace(reach, safe, task):
    fig = plt.figure(figsize=(15, 5))
    sets = [(np.ones(len(reach), bool), 1, "0.75", "Reachable"),
            (safe, 1, "b", "Safe"), (task, 4, "g", "Task area")]

    ax = fig.add_subplot(1, 3, 1, projection="3d")
    for mask, size, color, label in sets:
        ax.scatter(*reach[mask].T, s=size, c=color, label=label, depthshade=False)
    ax.view_init(elev=25, azim=35)
    ax.set_title("3D view")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.set_zlabel("Z (mm)")
    ax.set_box_aspect((1, 1, 1))
    ax.legend(loc="upper left", markerscale=6)

    # flat views keep the drawing order: grey, then blue, then green on top
    for i, (title, a, b, xl, yl) in enumerate([("Top view (X-Y)", 0, 1, "X (mm)", "Y (mm)"),
                                               ("Side view (Y-Z)", 1, 2, "Y (mm)", "Z (mm)")]):
        ax = fig.add_subplot(1, 3, i + 2)
        for mask, size, color, label in sets:
            ax.scatter(reach[mask, a], reach[mask, b], s=size, c=color, label=label)
        ax.set_title(title); ax.set_xlabel(xl); ax.set_ylabel(yl)
        ax.set_aspect("equal"); ax.grid(True)
    fig.tight_layout()
    return fig



if __name__ == "__main__":
    R6 = robot_model.model()
    print(R6)
    q0 = np.zeros(6)
    print("Tip pose at q = 0:\n", R6.fkine(q0))

    reach, safe, task = sample_workspace(R6)
    print(f"safe: {safe.sum()}, in task area: {task.sum()} of {len(reach)}")
    plot_workspace(reach, safe, task)

    R6.plot(q0, backend="pyplot", block=False)   # robot at q = 0
    R6.teach(q0)                                # sliders to move the joints
    plt.show()