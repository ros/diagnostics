# -*- coding: utf-8 -*-
# Software License Agreement (BSD License)
#
# Copyright (c) 2026, Rahul-cs50
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the Willow Garage nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import unittest
from unittest import mock

from diagnostic_common_diagnostics import sensors_monitor

from diagnostic_msgs.msg import DiagnosticStatus

from diagnostic_updater import DiagnosticStatusWrapper

import rclpy


HOT_CORE = 'Core 1:  +105.0°C  (high = +80.0°C, crit = +100.0°C)\n'


class TestSensorsMonitor(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('test_sensors_monitor')
        self.addCleanup(self.node.destroy_node)
        self.monitor = sensors_monitor.SensorsMonitor(self.node, 'host')

    def check(self, output):
        """Run one check on the given output of the sensors command."""
        with mock.patch.object(
                sensors_monitor, 'get_sensors', return_value=output.encode()):
            stat = self.monitor.monitor(DiagnosticStatusWrapper())
        return stat.level, stat.message, {v.key: v.value for v in stat.values}

    def test_missing_limit_does_not_hide_other_sensors(self):
        for line, key, value in (
            ('Core 0:  +40.0°C  (high = +80.0°C)', 'Core 0 Temperature', '40.0'),
            ('Core 0:  +40.0°C  (crit = +100.0°C)', 'Core 0 Temperature', '40.0'),
            ('Vcore Voltage:  1.20 V  (min = +0.80 V)', 'Vcore Voltage', '1.2'),
            ('Vcore Voltage:  1.20 V  (max = +1.60 V)', 'Vcore Voltage', '1.2'),
            ('CPU Fan Speed: 1000 RPM  (max = 7200 RPM)', 'CPU Fan Speed', '1000.0'),
        ):
            with self.subTest(line=line):
                self.assertEqual(self.check(line + '\n' + HOT_CORE), (
                    DiagnosticStatus.ERROR, 'Critical Temperature',
                    {key: value, 'Core 1 Temperature': '105.0'}))

    def test_reported_limit_is_checked_without_the_other(self):
        for line, level, message in (
            ('Core 0:  +90.0°C  (high = +80.0°C)',
             DiagnosticStatus.WARN, 'High Temperature'),
            ('Core 0:  +105.0°C  (crit = +100.0°C)',
             DiagnosticStatus.ERROR, 'Critical Temperature'),
            ('Vcore Voltage:  0.70 V  (min = +0.80 V)',
             DiagnosticStatus.ERROR, 'Low Voltage'),
            ('Vcore Voltage:  1.70 V  (max = +1.60 V)',
             DiagnosticStatus.ERROR, 'High Voltage'),
        ):
            with self.subTest(line=line):
                self.assertEqual(self.check(line + '\n')[:2], (level, message))

    def test_unreadable_sensor_does_not_hide_other_sensors(self):
        self.assertEqual(
            self.check('Core 0:  N/A  (high = +80.0°C, crit = +100.0°C)\n' + HOT_CORE),
            (DiagnosticStatus.ERROR, 'Critical Temperature',
             {'Core 1 Temperature': '105.0'}))


if __name__ == '__main__':
    unittest.main()
