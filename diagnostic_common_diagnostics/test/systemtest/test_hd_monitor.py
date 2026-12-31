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

from pathlib import Path
import tempfile
import unittest

from diagnostic_common_diagnostics.hd_monitor import HDMonitor

from diagnostic_msgs.msg import DiagnosticStatus

from diagnostic_updater import DiagnosticStatusWrapper

import rclpy
from rclpy.parameter import Parameter


class TestHDMonitor(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = HDMonitor()
        self.addCleanup(self.node.destroy_node)

        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.drive = Path(tmp.name).resolve() / 'drive'
        self.drive.mkdir()
        # Any amount of free space is fine, so only a failed check is an error.
        results = self.node.set_parameters([
            Parameter('path', value=str(self.drive)),
            Parameter('free_percent_low', value=-1),
            Parameter('free_percent_crit', value=-2),
        ])
        self.assertTrue(all(result.successful for result in results))

    def check(self):
        stat = self.node.check_disk_usage(DiagnosticStatusWrapper())
        return stat.level, {v.key: v.value for v in stat.values}

    def test_missing_path_is_rejected(self):
        result, = self.node.set_parameters(
            [Parameter('path', value=str(self.drive / 'missing'))])
        self.assertFalse(result.successful)
        self.assertIn('missing', result.reason)

        self.assertEqual(self.node.get_parameter('path').value, str(self.drive))
        level, values = self.check()
        self.assertEqual(level, DiagnosticStatus.OK)
        self.assertEqual(values['Name'], str(self.drive))

    def test_rejected_parameters_are_not_applied(self):
        result = self.node.set_parameters_atomically([
            Parameter('free_percent_low', value=101),
            Parameter('path', value=str(self.drive / 'missing')),
        ])
        self.assertFalse(result.successful)
        self.assertEqual(self.check()[0], DiagnosticStatus.OK)

    def test_path_disappears_and_returns(self):
        self.drive.rmdir()
        self.assertEqual(self.check(), (
            DiagnosticStatus.ERROR, {'Name': str(self.drive), 'Status': 'Error'}))

        self.drive.mkdir()
        self.assertEqual(self.check()[0], DiagnosticStatus.OK)


if __name__ == '__main__':
    unittest.main()
