import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
import matplotlib.patches as patches

L1 = 1.0
L2 = 0.8

def rotation_matrix(theta):
    return np.array([
        [np.cos(theta), -np.sin(theta)],
        [np.sin(theta),  np.cos(theta)]
    ])

def forward_kinematics(theta1, theta2):
    origin = np.array([0.0, 0.0])
    R1 = rotation_matrix(theta1)
    joint1 = origin + R1 @ np.array([L1, 0.0])
    R2 = rotation_matrix(theta1 + theta2)
    end = joint1 + R2 @ np.array([L2, 0.0])
    return origin, joint1, end

def inverse_kinematics(x, y):
    """
    Given target (x,y), return (theta1, theta2).
    Returns None if target is unreachable.
    """
    # check if target is reachable
    dist = np.sqrt(x**2 + y**2)
    if dist > L1 + L2 or dist < abs(L1 - L2):
        return None

    # solve for theta2 using cosine rule
    cos_t2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    cos_t2 = np.clip(cos_t2, -1.0, 1.0)  # numerical safety
    sin_t2 = np.sqrt(1 - cos_t2**2)       # elbow-up solution

    theta2 = np.arctan2(sin_t2, cos_t2)

    # solve for theta1
    k1 = L1 + L2 * cos_t2
    k2 = L2 * sin_t2
    theta1 = np.arctan2(y, x) - np.arctan2(k2, k1)

    return theta1, theta2

# --- plot setup ---
fig, ax = plt.subplots(figsize=(7, 7))
plt.subplots_adjust(bottom=0.05)
ax.set_xlim(-2.5, 2.5)
ax.set_ylim(-2.5, 2.5)
ax.set_aspect('equal')
ax.grid(True, alpha=0.3)
ax.axhline(0, color='gray', linewidth=0.5)
ax.axvline(0, color='gray', linewidth=0.5)

# reachable workspace circle
workspace = plt.Circle((0, 0), L1 + L2,
                        fill=False, linestyle='--',
                        color='gray', alpha=0.3, label='Workspace limit')
ax.add_patch(workspace)

# initial state
theta1_init = np.pi / 4
theta2_init = np.pi / 4
origin, joint1, end = forward_kinematics(theta1_init, theta2_init)

# arm drawing
link1, = ax.plot([origin[0], joint1[0]], [origin[1], joint1[1]],
                 'b-o', linewidth=3, markersize=8, label='Link 1')
link2, = ax.plot([joint1[0], end[0]], [joint1[1], end[1]],
                 'r-o', linewidth=3, markersize=8, label='Link 2')
end_point, = ax.plot(*end, 'g*', markersize=15, label='End effector')

# target point (draggable)
target, = ax.plot([1.2], [0.8], 'rx', markersize=14,
                  markeredgewidth=2.5, label='Target')

# trace
trace_x, trace_y = [], []
trace, = ax.plot([], [], 'g--', linewidth=0.8, alpha=0.5)

# status text
status_text = ax.text(0.02, 0.97, '', transform=ax.transAxes,
                      fontsize=9, verticalalignment='top',
                      bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.4))

ax.legend(loc='upper right', fontsize=9)

def update_arm(theta1, theta2):
    origin, joint1, end = forward_kinematics(theta1, theta2)
    link1.set_data([origin[0], joint1[0]], [origin[1], joint1[1]])
    link2.set_data([joint1[0], end[0]], [joint1[1], end[1]])
    end_point.set_data([end[0]], [end[1]])
    trace_x.append(end[0])
    trace_y.append(end[1])
    trace.set_data(trace_x, trace_y)
    status_text.set_text(
        f'End effector: ({end[0]:.2f}, {end[1]:.2f})\n'
        f'θ1: {np.degrees(theta1):.1f}°  θ2: {np.degrees(theta2):.1f}°'
    )
    fig.canvas.draw_idle()

def on_click(event):
    """Click anywhere on the plot to move the target there"""
    if event.inaxes != ax:
        return
    tx, ty = event.xdata, event.ydata
    target.set_data([tx], [ty])

    result = inverse_kinematics(tx, ty)
    if result is None:
        status_text.set_text(f'Target ({tx:.2f}, {ty:.2f}) unreachable!')
        status_text.set_bbox(dict(boxstyle='round',
                                  facecolor='#ffcccc', alpha=0.6))
        fig.canvas.draw_idle()
    else:
        theta1, theta2 = result
        status_text.set_bbox(dict(boxstyle='round',
                                  facecolor='wheat', alpha=0.4))
        update_arm(theta1, theta2)

fig.canvas.mpl_connect('button_press_event', on_click)

plt.suptitle('2D Robot Arm — Click anywhere to move the arm', fontsize=12)
update_arm(theta1_init, theta2_init)
plt.show()
