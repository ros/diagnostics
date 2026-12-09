#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""Tests for Updater.start() and Updater.stop()."""

import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray
from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import Updater
import rclpy
from rclpy.executors import SingleThreadedExecutor


def ok_task(stat):
    stat.summary(DiagnosticStatus.OK, 'OK')
    return stat


class TestUpdaterStartStop(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_updater_start_stop')
        self.messages = []
        self.node.create_subscription(
            DiagnosticArray, '/diagnostics', self.on_diagnostics, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    def tearDown(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown()

    def on_diagnostics(self, msg):
        # Count only this node's diagnostics: tests of other packages can
        # publish on /diagnostics at the same time.
        prefix = self.node.get_name() + ': '
        if any(status.name.startswith(prefix) for status in msg.status):
            self.messages.append(msg)

    def spin_until(self, done, timeout):
        end = time.monotonic() + timeout
        while not done() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)
        return done()

    def spin_for(self, duration):
        self.spin_until(lambda: False, duration)

    def test_stop_and_start(self):
        updater = Updater(self.node, period=0.1)
        updater.stop()
        # A task added while stopped does not publish its starting-up status.
        updater.add('task', ok_task)
        self.spin_for(0.5)
        self.assertEqual(len(self.messages), 0, 'a stopped updater published')

        updater.start()
        self.assertTrue(
            self.spin_until(lambda: len(self.messages) > 0, 2.0),
            'no update after start()')

        updater.stop()
        self.spin_for(0.2)  # let messages that were already sent arrive
        after_stop = len(self.messages)
        self.spin_for(0.5)
        self.assertEqual(
            len(self.messages), after_stop, 'updates continued after stop()')

        updater.force_update()
        self.assertTrue(
            self.spin_until(lambda: len(self.messages) > after_stop, 2.0),
            'force_update() did not publish while stopped')


if __name__ == '__main__':
    unittest.main()
