#!/usr/bin/env python3
"""Record one ROS bag per arm/disarm cycle, following onboard_ros_sensor."""
from datetime import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading

import rospy
from mavros_msgs.msg import State


class ReplayBagRecorder:
    def __init__(self, prefix, topics):
        self.prefix = Path(prefix).expanduser()
        self.topics = topics
        self.armed = False
        self.last_armed = False
        self.closed = threading.Event()
        self.process = None
        self.path = None
        self.state_sub = rospy.Subscriber('/mavros/state', State, self.on_state, queue_size=10)
        rospy.on_shutdown(self.closed.set)

    def on_state(self, state):
        if state.connected:
            self.armed = state.armed

    def start_recording(self):
        self.path = Path(f'{self.prefix}_{datetime.now():%Y-%m-%d-%H-%M-%S-%f}.bag')
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.process = subprocess.Popen(
                ['rosbag', 'record', '-O', str(self.path), *self.topics],
                start_new_session=True,
            )
        except OSError as error:
            rospy.logerr('Could not start rosbag: %s', error)
            return
        rospy.loginfo('ARM: recording %s', self.path)

    def stop_recording(self):
        process = self.process
        if process is None:
            return
        for sig, timeout in ((signal.SIGINT, 30.), (signal.SIGTERM, 5.), (signal.SIGKILL, 5.)):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    pass
            try:
                process.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                rospy.logerr('rosbag did not exit after %s', sig.name)
        # Sync only after rosbag has had the opportunity to flush and close.
        os.sync()
        self.process = None
        if process.returncode is None or not self.path.is_file():
            rospy.logerr('rosbag did not finalize %s; check for a .bag.active file', self.path)
        else:
            rospy.loginfo('Bag closed and synced: %s', self.path)

    def step(self):
        armed = self.armed
        if armed != self.last_armed:
            self.last_armed = armed
            if armed:
                self.start_recording()
            else:
                self.stop_recording()
        elif self.process is not None and self.process.poll() is not None:
            rospy.logerr('rosbag exited before disarm: %s', self.path)
            self.stop_recording()

    def run(self):
        try:
            while not rospy.is_shutdown():
                self.step()
                self.closed.wait(.1)
        finally:
            self.stop_recording()


if __name__ == '__main__':
    arguments = rospy.myargv(argv=sys.argv)[1:]
    if len(arguments) < 2:
        raise SystemExit('Usage: replay_bag_recorder.py PREFIX TOPIC [TOPIC ...]')
    rospy.init_node('replay_recorder')
    ReplayBagRecorder(arguments[0], arguments[1:]).run()
