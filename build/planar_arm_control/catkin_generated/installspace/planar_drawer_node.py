#!/usr/bin/env python3
import os
import csv
import sys
import threading
import rospy
import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from trajectory_generator import NPolygonTrajectory
from osc_controller import OperationalSpaceController


class JointStateReader:
    def __init__(self):
        self._lock = threading.Lock()
        self.joint_names = ['joint1', 'joint2']
        self.q = np.zeros(2)
        self.qdot = np.zeros(2)
        self.ready = False
        rospy.Subscriber('/joint_states', JointState, self._callback, queue_size=1)

    def _callback(self, msg):
        if not all(name in msg.name for name in self.joint_names):
            return
        indices = [msg.name.index(name) for name in self.joint_names]
        if any(i >= len(msg.position) for i in indices):
            return

        velocities = np.zeros(2)
        if len(msg.velocity) > max(indices):
            velocities = np.array([msg.velocity[i] for i in indices])
        with self._lock:
            self.q = np.array([msg.position[i] for i in indices])
            self.qdot = velocities
            self.ready = True

    def get_state(self):
        with self._lock:
            return self.q.copy(), self.qdot.copy()


class PlanarDrawerNode:
    def __init__(self):
        rospy.init_node('planar_drawer_node', anonymous=False)
        n = rospy.get_param('~n', 5)
        radius = rospy.get_param('~radius', 0.25)
        alpha = rospy.get_param('~corner_radius', 0.10)
        period = rospy.get_param('~period', 10.0)
        self.loop_rate_hz = rospy.get_param('~loop_rate', 100)
        self.start_delay = rospy.get_param('~start_delay', 1.0)
        # Shorter ramp/blend by default to keep polygon corners sharp (better tracking)
        self.ramp_time = rospy.get_param('~ramp_time', 0.5)
        self.blend_time = rospy.get_param('~blend_time', 0.2)
        kp = rospy.get_param('~Kp', 100.0)
        kd = rospy.get_param('~Kd', 20.0)
        gamma = rospy.get_param('~Gamma', 6.0)
        tau_max = rospy.get_param('~tau_max', 50.0)
        # Use OSC by default for accurate operational-space tracking
        self.control_mode = rospy.get_param('~control_mode', 'osc')
        self.elbow_up = rospy.get_param('~elbow_up', False)

        self.trajectory = NPolygonTrajectory(
            n=n,
            radius=radius,
            center=(0.6, 0.0),
            period=period,
            alpha=alpha,
            phase=np.pi / 2,
        )
        self.controller = OperationalSpaceController(Kp=kp, Kd=kd, Gamma=gamma, tau_max=tau_max)
        self.joint_state = JointStateReader()
        self.pub_tau = [
            rospy.Publisher('/joint1_effort_controller/command', Float64, queue_size=1),
            rospy.Publisher('/joint2_effort_controller/command', Float64, queue_size=1),
        ]
        rospy.loginfo('planar_drawer_node params: control_mode=%s, elbow_up=%s, Kp=%.1f, Kd=%.1f, Gamma=%.1f, tau_max=%.1f, ramp_time=%.2f, blend_time=%.2f',
                      self.control_mode, self.elbow_up, kp, kd, gamma, tau_max, self.ramp_time, self.blend_time)
        self.pub_desired_marker = rospy.Publisher('/planar_arm/desired_path_marker', Marker, queue_size=1, latch=True)
        self.pub_actual_marker = rospy.Publisher('/planar_arm/actual_path_marker', Marker, queue_size=1)
        self.actual_marker = self._make_line_marker('actual_path', 0, (1.0, 0.05, 0.02, 1.0), 0.012)
        self._publish_desired_path()
        self.start_time = None
        self.last_time = None
        self.rate = rospy.Rate(self.loop_rate_hz)
        self.log_file = rospy.get_param('~log_file', os.path.expanduser('~/.ros/planar_arm_control_log.csv'))
        self._init_log()
        self._started = False
        self.initial_x = None

    def _init_log(self):
        os.makedirs(os.path.dirname(self.log_file), exist_ok=True)
        with open(self.log_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'time', 'q1', 'q2', 'qdot1', 'qdot2',
                'x', 'y', 'xd', 'yd', 'error',
                'tau1', 'tau2', 'theta_hat1', 'theta_hat2'
            ])

    def _save_log(self, t, q, qdot, x, xd, tau):
        with open(self.log_file, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                t, q[0], q[1], qdot[0], qdot[1],
                x[0], x[1], xd[0], xd[1], np.linalg.norm(xd - x),
                tau[0], tau[1], self.controller.theta_hat[0], self.controller.theta_hat[1]
            ])

    def _make_line_marker(self, namespace, marker_id, rgba, width):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = width
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
        return marker

    def _point_msg(self, xy):
        point = Point()
        point.x = float(xy[0])
        point.y = float(xy[1])
        point.z = 0.08
        return point

    def _publish_desired_path(self):
        marker = self._make_line_marker('desired_path', 1, (0.0, 0.25, 1.0, 1.0), 0.008)
        marker.points = [self._point_msg(point) for point in self.trajectory.get_full_path(500)]
        marker.header.stamp = rospy.Time.now()
        self.pub_desired_marker.publish(marker)

    def _publish_actual_path(self, x):
        self.actual_marker.header.stamp = rospy.Time.now()
        self.actual_marker.points.append(self._point_msg(x))
        if len(self.actual_marker.points) > 2000:
            self.actual_marker.points = self.actual_marker.points[-2000:]
        self.pub_actual_marker.publish(self.actual_marker)

    def _blend_reference(self, t):
        xd_path, dxd_path, ddxd_path = self.trajectory.sample(t)
        if self.initial_x is None or self.blend_time <= 1e-6 or t >= self.blend_time:
            return xd_path, dxd_path, ddxd_path

        s = t / self.blend_time
        h = 10.0*s**3 - 15.0*s**4 + 6.0*s**5
        hdot = (30.0*s**2 - 60.0*s**3 + 30.0*s**4) / self.blend_time
        hddot = (60.0*s - 180.0*s**2 + 120.0*s**3) / (self.blend_time**2)
        delta = xd_path - self.initial_x
        xd = self.initial_x + h * delta
        dxd = hdot * delta + h * dxd_path
        ddxd = hddot * delta + 2.0 * hdot * dxd_path + h * ddxd_path
        return xd, dxd, ddxd

    def run(self):
        rospy.loginfo('Planar drawer node started')
        while not rospy.is_shutdown():
            if not self.joint_state.ready:
                self.rate.sleep()
                continue
            q, qdot = self.joint_state.get_state()
            now = rospy.Time.now()
            if not self._started:
                self.initial_x = self.controller.kin.forward_kinematics(q)
                self.start_time = now + rospy.Duration.from_sec(self.start_delay)
                self.last_time = now
                self._started = True
                rospy.loginfo('Joint feedback ready; controller will start in %.2f s', self.start_delay)

            if now < self.start_time:
                self.pub_tau[0].publish(Float64(data=0.0))
                self.pub_tau[1].publish(Float64(data=0.0))
                self.rate.sleep()
                continue

            t = (now - self.start_time).to_sec()
            dt = max((now - self.last_time).to_sec(), 1.0 / self.loop_rate_hz)
            self.last_time = now
            xd, dxd, ddxd = self._blend_reference(t)
            ramp = min(1.0, max(0.0, t / self.ramp_time)) if self.ramp_time > 1e-6 else 1.0
            x = self.controller.kin.forward_kinematics(q)
            if self.control_mode == 'osc':
                tau_cmd = self.controller.compute_control(t, q, qdot, xd, ramp * dxd, ramp * ddxd, dt=dt)
            else:
                tau_cmd = self.controller.compute_ik_joint_control(
                    t, q, qdot, xd, ramp * dxd, ramp * ddxd, dt=dt, elbow_up=self.elbow_up
                )
            tau = ramp * tau_cmd
            self.pub_tau[0].publish(Float64(data=tau[0]))
            self.pub_tau[1].publish(Float64(data=tau[1]))
            self._publish_actual_path(x)
            self._save_log(t, q, qdot, x, xd, tau)
            self.rate.sleep()


if __name__ == '__main__':
    try:
        PlanarDrawerNode().run()
    except rospy.ROSInterruptException:
        pass
