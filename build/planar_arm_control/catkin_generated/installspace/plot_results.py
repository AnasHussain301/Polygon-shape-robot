#!/usr/bin/env python3
import os
import csv
import matplotlib.pyplot as plt

LOG_PATH = os.path.expanduser('~/.ros/planar_arm_control_log.csv')

if not os.path.isfile(LOG_PATH):
    raise FileNotFoundError(f'Log file not found: {LOG_PATH}')

with open(LOG_PATH, 'r') as f:
    reader = csv.DictReader(f)
    times, q1, q2, qdot1, qdot2, tau1, tau2, theta1, theta2 = ([] for _ in range(9))
    for row in reader:
        times.append(float(row['time']))
        q1.append(float(row['q1']))
        q2.append(float(row['q2']))
        qdot1.append(float(row['qdot1']))
        qdot2.append(float(row['qdot2']))
        tau1.append(float(row['tau1']))
        tau2.append(float(row['tau2']))
        theta1.append(float(row['theta_hat1']))
        theta2.append(float(row['theta_hat2']))

plt.figure(figsize=(10, 8))
plt.subplot(3, 1, 1)
plt.plot(times, q1, label='q1')
plt.plot(times, qdot1, '--', label='q1 dot')
plt.plot(times, q2, label='q2')
plt.plot(times, qdot2, '--', label='q2 dot')
plt.title('Joint Tracking and Velocity')
plt.xlabel('time [s]')
plt.ylabel('rad / rad/s')
plt.legend()
plt.grid(True)

plt.subplot(3, 1, 2)
plt.plot(times, tau1, label='tau1')
plt.plot(times, tau2, label='tau2')
plt.title('Control Torques')
plt.xlabel('time [s]')
plt.ylabel('Nm')
plt.legend()
plt.grid(True)

plt.subplot(3, 1, 3)
plt.plot(times, theta1, label='theta_hat1')
plt.plot(times, theta2, label='theta_hat2')
plt.title('Adaptive Friction Estimates')
plt.xlabel('time [s]')
plt.ylabel('estimate')
plt.legend()
plt.grid(True)

plt.tight_layout()
out_path = os.path.expanduser('~/planar_arm_control_tracking.png')
plt.savefig(out_path, dpi=150)
print(f'Saved plot to {out_path}')
