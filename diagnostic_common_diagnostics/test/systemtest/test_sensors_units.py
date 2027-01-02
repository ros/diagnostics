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


class TestSensorsUnits(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('test_sensors_units')
        self.addCleanup(self.node.destroy_node)
        self.monitor = sensors_monitor.SensorsMonitor(self.node, 'host')

    def check(self, line):
        """Return the level, message and only value for a line of the sensors command."""
        with mock.patch.object(
                sensors_monitor, 'get_sensors', return_value=(line + '\n').encode()):
            stat = self.monitor.monitor(DiagnosticStatusWrapper())
        value, = stat.values
        return stat.level, stat.message, value.value

    def test_reading_with_a_prefix_is_compared_in_volts(self):
        limits = ' (min =  +0.80 V, max =  +1.60 V)'
        for reading, expected in (
            ('  1.10 V ', (DiagnosticStatus.OK, 'OK', '1.1')),
            ('984.00 mV', (DiagnosticStatus.OK, 'OK', '0.984')),
            ('700.00 mV', (DiagnosticStatus.ERROR, 'Low Voltage', '0.7')),
            ('  1.70 V ', (DiagnosticStatus.ERROR, 'High Voltage', '1.7')),
        ):
            with self.subTest(reading=reading):
                self.assertEqual(self.check('Vcore Voltage: ' + reading + limits), expected)

    def test_negative_limits_keep_their_sign(self):
        limits = ' V  (min = -13.20 V, max = -10.80 V)'
        for reading, expected in (
            ('-11.90', (DiagnosticStatus.OK, 'OK', '-11.9')),
            ('-14.00', (DiagnosticStatus.ERROR, 'Low Voltage', '-14.0')),
            ('-10.00', (DiagnosticStatus.ERROR, 'High Voltage', '-10.0')),
        ):
            with self.subTest(reading=reading):
                self.assertEqual(self.check('-12V Voltage: ' + reading + limits), expected)

    def test_lower_critical_limit_is_not_the_critical_limit(self):
        self.assertEqual(
            self.check('CPU Temperature: +45.0°C  '
                       '(high = +80.0°C, crit = +100.0°C, crit low = -40.0°C)'),
            (DiagnosticStatus.OK, 'OK', '45.0'))


if __name__ == '__main__':
    unittest.main()
