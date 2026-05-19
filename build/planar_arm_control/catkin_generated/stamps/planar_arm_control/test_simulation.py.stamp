#!/usr/bin/env python3
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from trajectory_generator import NPolygonTrajectory
from osc_controller import OperationalSpaceController, PlanarArmKinematics, RobotDynamics

BASE_DIR = os.path.dirname(os.path.realpath(__file__))


def simulate(n, T=8.0, dt=0.01, true_friction=0.5):
    kin = PlanarArmKinematics()
    dyn = RobotDynamics()
    ctrl = OperationalSpaceController(Kp=150.0, Kd=25.0, Gamma=8.0)
    traj = NPolygonTrajectory(n=n, radius=0.25, center=(0.6, 0.0), period=8.0, alpha=0.12)

    q = kin.inverse_kinematics(traj.sample(0.0)[0])
    qdot = np.zeros(2)
    x_log = []
    xd_log = []

    def dynamics(q, qdot, tau):
        M = dyn.mass_matrix(q)
        C = dyn.coriolis_matrix(q, qdot)
        return np.linalg.solve(M, tau - C @ qdot - true_friction * qdot)

    for step in range(int(T / dt)):
        t = step * dt
        xd, dxd, ddxd = traj.sample(t)
        tau = ctrl.compute_control(t, q, qdot, xd, dxd, ddxd)
        k1 = dynamics(q, qdot, tau)
        k2 = dynamics(q + 0.5 * dt * qdot, qdot + 0.5 * dt * k1, tau)
        k3 = dynamics(q + 0.5 * dt * (qdot + 0.5 * dt * k1), qdot + 0.5 * dt * k2, tau)
        k4 = dynamics(q + dt * (qdot + dt * k3), qdot + dt * k3, tau)
        q += (dt / 6.0) * (qdot + 2.0 * (qdot + 0.5 * dt * k1) + 2.0 * (qdot + 0.5 * dt * k2) + (qdot + dt * k3))
        qdot += (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        x_log.append(kin.forward_kinematics(q).copy())
        xd_log.append(xd.copy())

    x_arr = np.array(x_log)
    xd_arr = np.array(xd_log)
    e_ss = np.mean(np.linalg.norm(x_arr[-200:] - xd_arr[-200:], axis=1)) * 1000.0
    return x_arr, xd_arr, ctrl.get_logs(), traj.get_full_path(), e_ss


if __name__ == '__main__':
    ns = [3, 4, 5, 6, 8]
    colors = ['red', 'blue', 'green', 'orange', 'purple']
    labels = {3: 'Triangle', 4: 'Square', 5: 'Pentagon', 6: 'Hexagon', 8: 'Octagon'}

    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    fig.suptitle('Polygon Tracking — All n values', fontsize=14, fontweight='bold')

    print("\n{'n':>3} {'Shape':>10} {'SS Error (mm)':>15}")
    print('-' * 34)

    for i, n in enumerate(ns):
        print(f'  Simulating n={n}...', end='', flush=True)
        x, xd, logs, path, e_ss = simulate(n)
        print(f'  SS error = {e_ss:.2f} mm')

        ax = axes[i // 3][i % 3]
        ax.plot(path[:, 0], path[:, 1], 'b--', alpha=0.4, lw=1.5, label='Desired')
        ax.plot(x[:, 0], x[:, 1], colors[i], lw=1.2, label='Actual')
        ax.set_title(f'n={n} ({labels[n]})\nSS Error={e_ss:.2f}mm')
        ax.set_aspect('equal'); ax.grid(True, alpha=0.3)
        ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
        ax.legend(fontsize=7)

    ax = axes[1][2]
    for i, n in enumerate(ns):
        _, _, logs, _, _ = simulate(n, T=8.0)
        ax.plot(logs['t'], logs['V'], colors[i], label=f'n={n}', lw=1.2)
    ax.set_title('Lyapunov V(t) — Must Decrease')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('V(t)')
    ax.legend(fontsize=7); ax.grid(True, alpha=0.3)

    plt.tight_layout()
    results_path = os.path.join(os.path.dirname(BASE_DIR), 'results.png')
    plt.savefig(results_path, dpi=150)
    print(f'\nPlot saved to {results_path}')
