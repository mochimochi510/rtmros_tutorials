#!/usr/bin/env python3
"""Adapt joint commands to bounded hrpsys trajectories.

A fault latches until the operator clears it with /admittance/reset_fault.
"""
import math
from concurrent.futures import Future
from threading import RLock, Thread
import time
import xml.etree.ElementTree as ET

import rospy
import rosgraph
from controller_manager_msgs.srv import ListControllers, SwitchController, SwitchControllerRequest
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, TriggerResponse
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from nextage_tutorials.ft_admittance_validation import TORQUE_LIMIT_NM

SIDES = {'larm': 'left', 'rarm': 'right'}
FORCE_STOP_LIMIT_N = 80.0
WRENCH_LIMITS = (FORCE_STOP_LIMIT_N,) * 3 + (TORQUE_LIMIT_NM,) * 3
COMMAND_TOPIC = '/fullbody_controller/command'
JOINT_COMMAND_TOPIC = '/admittance/joint_commands'
MONITOR_TIMEOUT = .25
FULL = ['CHEST_JOINT0', 'HEAD_JOINT0', 'HEAD_JOINT1'] + [
    f'{arm}_JOINT{i}' for arm in ('LARM', 'RARM') for i in range(6)]


def async_call(function, *args):
    future = Future()

    def invoke():
        try:
            future.set_result(function(*args))
        except Exception as exc:
            future.set_exception(exc)

    Thread(target=invoke, daemon=True).start()
    return future


class TopicAdapter:
    def __init__(self):
        self.arms = rospy.get_param('~arms', ['larm', 'rarm'])
        self.require_enable = rospy.get_param('~require_enable', False)
        self.state_lock = RLock()
        self.positions, self.wrenches, self.wrench_times = {}, {}, {}
        self.joint_time = self.command_time = self.enable_time = 0.
        self.enabled = self.fault = False
        self.active, self.anchor, self.last_sent, self.commands = set(), {}, {}, {}
        self.inactive = set()
        self.stop_request = None
        self.activation_stamp = 0
        self.activation_time = self.sent_time = 0.
        self.started = False
        self.chest = None
        self.controller_time = 0.
        self.publisher_time = None
        self.publisher_counts = {}
        root = ET.fromstring(rospy.get_param('/admittance/robot_description'))
        self.limits = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                       for j in root.findall('joint') if j.find('limit') is not None}
        self.pub = rospy.Publisher(COMMAND_TOPIC, JointTrajectory, queue_size=1)
        self.list_client = self.create_list_client()
        self.stop_client = rospy.ServiceProxy('/admittance/controller_manager/switch_controller', SwitchController)
        self.joint_subscription = rospy.Subscriber('/joint_states', JointState, self.joints, queue_size=1)
        self.command_subscription = rospy.Subscriber(JOINT_COMMAND_TOPIC, JointState, self.command, queue_size=1)
        self.enable_subscription = rospy.Subscriber('/admittance/gui_enable', Bool, self.enable, queue_size=1)
        self.reset_service = rospy.Service('/admittance/reset_fault', Trigger, self.reset_fault)
        self.wrench_subscriptions = [
            rospy.Subscriber(f'/{SIDES[arm]}_ft/force_torque_compensated', WrenchStamped,
                             lambda msg, arm=arm: self.wrench(arm, msg), queue_size=1)
            for arm in self.arms]
        self.timer = rospy.Timer(rospy.Duration(.04), self.tick)
        self.activity_thread = Thread(target=self.poll_activity, daemon=True)
        self.publisher_thread = Thread(target=self.poll_publishers, daemon=True)
        self.publisher_thread.start()
        self.activity_thread.start()

    @staticmethod
    def create_list_client():
        return rospy.ServiceProxy('/admittance/controller_manager/list_controllers',
                                  ListControllers, persistent=True)

    def poll_activity(self):
        while not rospy.is_shutdown():
            requested = time.monotonic()
            try:
                response = self.list_client()
            except (rospy.ROSException, rospy.ServiceException, rospy.exceptions.TransportException, OSError) as exc:
                with self.state_lock:
                    self.controller_time = 0.
                    self.inactive.clear()
                self.list_client.close()
                self.list_client = self.create_list_client()
                rospy.logwarn_throttle(1., f'Cannot read controller state: {exc}')
            else:
                received = time.monotonic()
                with self.state_lock:
                    if received-requested < MONITOR_TIMEOUT:
                        self.activity(response)
                        self.controller_time = received
                    else:
                        self.controller_time = 0.
                        self.inactive.clear()
            time.sleep(.04)

    def poll_publishers(self):
        master = rosgraph.Master(rospy.get_name())
        while not rospy.is_shutdown():
            requested = time.monotonic()
            try:
                publishers, _, _ = master.getSystemState()
            except (rosgraph.MasterError, rosgraph.MasterFailure, OSError) as exc:
                with self.state_lock:
                    self.publisher_time = 0.
                    self.publisher_counts.clear()
                rospy.logwarn_throttle(1., f'Cannot read command publisher state: {exc}')
            else:
                received = time.monotonic()
                with self.state_lock:
                    if received-requested < MONITOR_TIMEOUT:
                        self.publisher_counts = {topic: len(nodes) for topic, nodes in publishers}
                        self.publisher_time = received
                    else:
                        self.publisher_time = 0.
                        self.publisher_counts.clear()
            time.sleep(.04)

    def count_publishers(self, topic):
        return self.publisher_counts.get(rospy.resolve_name(topic), 0)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.to_nsec()

    def fresh_message(self, msg):
        return -.1 <= (rospy.Time.now().to_nsec()-self.stamp(msg))/1e9 < .25

    def joints(self, msg):
        with self.state_lock:
            if not self.fresh_message(msg) or len(msg.name) != len(msg.position):
                return
            positions = dict(zip(msg.name, msg.position))
            if not all(name in positions and math.isfinite(positions[name]) for name in FULL):
                return
            self.positions, self.joint_time = positions, time.monotonic()

    def wrench(self, arm, msg):
        with self.state_lock:
            w = msg.wrench
            values = [w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z]
            if (self.fresh_message(msg) and msg.header.frame_id == arm.upper()+'_FTSENSOR_SENSOR_Link'
                    and all(math.isfinite(v) for v in values)):
                self.wrenches[arm], self.wrench_times[arm] = values, time.monotonic()

    def enable(self, msg):
        with self.state_lock:
            self.enabled, self.enable_time = msg.data, time.monotonic()

    def activity(self, msg):
        with self.state_lock:
            states = {c.name: c.state for c in msg.controller}
            known = {arm: states[arm+'_cartesian_compliance_controller'] for arm in self.arms
                     if arm+'_cartesian_compliance_controller' in states}
            active = {arm for arm, state in known.items() if state == 'running'}
            self.inactive = {arm for arm, state in known.items() if state in ('initialized', 'stopped')}
            if active != self.active:
                for arm in active-self.active:
                    for i in range(6):
                        name = f'{arm.upper()}_JOINT{i}'
                        self.anchor.pop(name, None)
                        self.last_sent.pop(name, None)
                if not self.active and active:
                    self.chest = None
                    self.started = False
                    self.sent_time = time.monotonic()
                self.activation_time = time.monotonic()
                self.commands.clear()
                self.command_time = 0.
                self.activation_stamp = rospy.Time.now().to_nsec()
                self.active = active

    def command(self, msg):
        with self.state_lock:
            if (self.active and not self.fault and self.fresh_message(msg) and self.stamp(msg) >= self.activation_stamp
                    and len(msg.name) == len(msg.position)):
                self.commands = dict(zip(msg.name, msg.position))
                self.command_time = time.monotonic()

    def fail(self, reason):
        if self.fault:
            return
        self.fault = True
        rospy.logerr('Transport stopped: '+reason+'. Clear with /admittance/reset_fault.')
        req = SwitchControllerRequest()
        req.stop_controllers = [arm+'_cartesian_compliance_controller' for arm in self.active]
        req.strictness = req.BEST_EFFORT
        req.timeout = 3.
        if req.stop_controllers:
            self.stop_request = async_call(self.stop_client, req)
            self.stop_request.add_done_callback(self.stop_completed)

    def stop_completed(self, future):
        try:
            if not future.result().ok:
                rospy.logerr('Controller deactivation was not confirmed; transport remains stopped.')
        except Exception as exc:
            rospy.logerr(f'Controller deactivation failed: {exc}; transport remains stopped.')

    def force_feedback_fresh(self, now):
        return all(now-self.wrench_times.get(arm, 0.) < .25 for arm in self.arms)

    def command_path_ready(self):
        return self.pub.get_num_connections() > 0 and self.count_publishers(COMMAND_TOPIC) == 1

    def wrench_exceeds_limit(self, arm):
        return any(abs(value) > limit for value, limit in zip(self.wrenches[arm], WRENCH_LIMITS))

    def reset_fault(self, _request):
        with self.state_lock:
            response = TriggerResponse()
            if not self.fault:
                response.success = True
                response.message = 'No admittance fault is latched'
                return response
            now = time.monotonic()
            if self.stop_request is not None and not self.stop_request.done():
                response.message = 'Waiting for controller deactivation'
            elif now-self.controller_time >= MONITOR_TIMEOUT:
                response.message = 'Waiting for fresh controller state'
            elif self.inactive != set(self.arms):
                response.message = 'All configured admittance controllers must be inactive before reset'
            elif self.publisher_time is None or now-self.publisher_time >= MONITOR_TIMEOUT:
                response.message = 'Waiting for fresh command publisher state'
            elif now-self.joint_time >= .25 or not self.force_feedback_fresh(now):
                response.message = 'Waiting for fresh joint and compensated force/torque feedback'
            elif not self.command_path_ready():
                response.message = 'Command bridge missing or another command publisher is running'
            elif self.count_publishers(JOINT_COMMAND_TOPIC) != 1:
                response.message = 'Expected exactly one admittance joint-command publisher'
            elif any(self.wrench_exceeds_limit(arm) for arm in self.arms):
                response.message = 'External wrench still exceeds the commissioning limit'
            else:
                self.stop_request = None
                self.commands.clear()
                self.command_time = 0.
                self.anchor.clear()
                self.last_sent.clear()
                self.chest = None
                self.enabled = self.started = self.fault = False
                self.enable_time = 0.
                response.success = True
                response.message = 'Admittance fault cleared. Controllers remain inactive.'
                rospy.loginfo(response.message)
            return response

    def tick(self, _event):
        with self.state_lock:
            now = time.monotonic()
            ft_fresh = self.force_feedback_fresh(now)
            if not self.active or self.fault:
                return
            if now-self.controller_time >= MONITOR_TIMEOUT:
                return self.fail('stale controller state')
            if self.publisher_time is None and now-self.activation_time < MONITOR_TIMEOUT:
                return
            if self.publisher_time is None or now-self.publisher_time >= MONITOR_TIMEOUT:
                return self.fail('stale command publisher state')
            if now-self.joint_time >= .25 or not ft_fresh:
                if not self.started and now-self.activation_time < 2.:
                    return
                return self.fail('stale joint/FT data')
            self.started = True
            if self.chest is None:
                self.chest = self.positions['CHEST_JOINT0']
            if self.require_enable and (not self.enabled or now-self.enable_time > .3):
                return self.fail('GUI enable lease expired')
            if not self.command_path_ready():
                return self.fail('command bridge missing or another command publisher is running')
            if self.count_publishers(JOINT_COMMAND_TOPIC) != 1:
                return self.fail('expected exactly one admittance joint-command publisher')
            if abs(self.positions['CHEST_JOINT0']-self.chest) > .005:
                return self.fail('chest moved')
            if not self.commands and now-self.activation_time < 2.:
                return
            if not self.commands or now-self.command_time >= .25:
                return self.fail('stale controller commands')
            targets = self.positions.copy()
            for arm in self.active:
                if self.wrench_exceeds_limit(arm):
                    return self.fail('external wrench exceeds commissioning limit')
                for i in range(6):
                    name = f'{arm.upper()}_JOINT{i}'
                    value = self.commands.get(name, math.nan)
                    low, high = self.limits[name]
                    self.anchor.setdefault(name, self.positions[name])
                    self.last_sent.setdefault(name, self.positions[name])
                    if not math.isfinite(value):
                        return self.fail(f'{name}: joint command is missing or non-finite')
                    if not low <= value <= high:
                        return self.fail(f'{name}: target {value:.4f} rad outside joint limits [{low:.4f}, {high:.4f}]')
                    offset = abs(value-self.anchor[name])
                    tracking_error = abs(value-self.positions[name])
                    if offset > .10 or tracking_error > .05:
                        return self.fail(f'{name}: joint command exceeds commissioning envelope '
                                         f'(offset {offset:.4f}/0.10 rad, tracking error {tracking_error:.4f}/0.05 rad)')
                    step = .1*min(now-self.sent_time, .08)
                    value = max(self.last_sent[name]-step, min(self.last_sent[name]+step, value))
                    targets[name] = max(self.positions[name]-.01, min(self.positions[name]+.01, value))
            msg = JointTrajectory(joint_names=FULL)
            point = JointTrajectoryPoint(positions=[targets[n] for n in FULL])
            point.time_from_start = rospy.Duration(.1)
            msg.points = [point]
            self.pub.publish(msg)
            self.last_sent.update(targets)
            self.sent_time = now


def main():
    rospy.init_node('admittance_transport')
    node = TopicAdapter()
    try:
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        node.timer.shutdown()


if __name__ == '__main__':
    main()
