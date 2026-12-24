#!/usr/bin/env python3

import time
from pathlib import Path

import roslaunch
import rospy

from nextage_tutorials.admittance_detection import ARMS, detect_arms
from nextage_tutorials.ft_payload import load_calibration


def main():
    rospy.init_node('admittance_sensor_detection')
    input_topics = {
        arm: rospy.get_param(f'~{side}_input_topic', f'/{side}_ft/force_torque')
        for arm, side in ARMS.items()
    }
    arms = detect_arms(skip_compensated=True, input_topics=input_topics)
    parameters = {}
    for arm in arms:
        side = ARMS[arm]
        path = rospy.get_param(f'~{side}_calibration_file',
                               str(Path.home() / '.ros' / 'nextage' / f'{arm}_ft_payload.yaml'))
        load_calibration(path, arm.upper() + '_FTSENSOR_SENSOR_Link', 'WAIST')
        parameters[arm] = {
            'arm': arm,
            'input_topic': input_topics[arm],
            'output_topic': f'/{side}_ft/force_torque_compensated',
            'sensor_frame': arm.upper() + '_FTSENSOR_SENSOR_Link',
            'base_frame': 'WAIST',
            'output_file': path,
            'load_file': path,
            'reverse_vertical_force': rospy.get_param(f'~{side}_reverse_vertical_force', False),
        }
    if not arms:
        return
    launcher = roslaunch.scriptapi.ROSLaunch()
    launcher.start()
    processes = []
    try:
        for arm in arms:
            name = arm + '_ft_compensation'
            namespace = rospy.get_namespace()
            for key, value in parameters[arm].items():
                rospy.set_param(namespace + name + '/' + key, value)
            processes.append(launcher.launch(roslaunch.core.Node(
                'nextage_tutorials', 'ft_payload_identification.py',
                name=name, namespace=namespace, output='screen')))
        while not rospy.is_shutdown() and any(process.is_alive() for process in processes):
            launcher.spin_once()
            time.sleep(.1)
    finally:
        launcher.stop()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
