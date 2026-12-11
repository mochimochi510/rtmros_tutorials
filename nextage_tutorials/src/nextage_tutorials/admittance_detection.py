import math
import time
from threading import Lock

import rosgraph
import rospy
from geometry_msgs.msg import WrenchStamped


ARMS = {'larm': 'left', 'rarm': 'right'}


def detect_arms(timeout=5.0, skip_compensated=False, input_topics=None):
    if input_topics is None:
        input_topics = {arm: f'/{side}_ft/force_torque' for arm, side in ARMS.items()}
    seen = {}
    seen_lock = Lock()
    subscriptions = []

    def receive(arm, msg):
        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        w = msg.wrench
        values = (w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z)
        if (-.1 <= age < .25 and msg.header.frame_id == arm.upper()+'_FTSENSOR_SENSOR_Link'
                and all(math.isfinite(v) for v in values)):
            with seen_lock:
                seen[arm] = time.monotonic()

    try:
        for arm in ARMS:
            subscriptions.append(rospy.Subscriber(
                input_topics[arm], WrenchStamped,
                lambda msg, arm=arm: receive(arm, msg), queue_size=5))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if rospy.is_shutdown():
                raise rospy.ROSInterruptException('Sensor detection interrupted')
            time.sleep(.05)
        with seen_lock:
            arms = [arm for arm in ARMS if time.monotonic()-seen.get(arm, 0.) < .25]
        if not arms:
            raise RuntimeError('No live force sensors: start the FT drivers/bridge before this launch')
        rospy.loginfo('Detected force sensors: ' + ', '.join(arms))
        if skip_compensated:
            publishers, _, _ = rosgraph.Master(rospy.get_name()).getSystemState()
            published = {topic for topic, nodes in publishers if nodes}
            arms = [arm for arm in arms if rospy.resolve_name(
                f'/{ARMS[arm]}_ft/force_torque_compensated') not in published]
        return arms
    finally:
        for subscription in subscriptions:
            subscription.unregister()
