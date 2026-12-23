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

import errno
import socket
import threading
import time
import unittest
from unittest import mock

from diagnostic_common_diagnostics.ntp_monitor import NTPMonitor

from diagnostic_msgs.msg import DiagnosticStatus

import ntplib

import rclpy


class FakeNTPServer:
    """A local NTP server that answers with the current time or with garbage."""

    def __init__(self):
        self.healthy = True
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(('127.0.0.1', 0))
        self._socket.settimeout(0.1)
        self.port = self._socket.getsockname()[1]
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve)
        self._thread.start()

    def _serve(self):
        while not self._stop.is_set():
            try:
                _, address = self._socket.recvfrom(256)
            except socket.timeout:
                continue
            reply = b'garbage'
            if self.healthy:
                now = ntplib.system_to_ntp_time(time.time())
                packet = ntplib.NTPPacket(version=3, mode=4, tx_timestamp=now)
                packet.orig_timestamp = now
                packet.recv_timestamp = now
                reply = packet.to_data()
            self._socket.sendto(reply, address)

    def close(self):
        self._stop.set()
        self._thread.join()
        self._socket.close()


class TestNTPMonitor(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.server = FakeNTPServer()
        self.addCleanup(self.server.close)
        # 100 s and 200 s (in us), the offset itself is not tested
        self.monitor = NTPMonitor(
            '127.0.0.1', self.server.port, offset=100000000, error_offset=200000000)
        self.addCleanup(self.monitor.destroy_node)

    def check(self):
        """Run one check and return the host status and the self test status."""
        self.monitor.checkCB()
        self.assertEqual(len(self.monitor.current_msg.status), 2)
        return self.monitor.current_msg.status

    def test_values_do_not_accumulate(self):
        self.server.healthy = False
        for _ in range(3):
            for status in self.check():
                self.assertEqual(status.level, DiagnosticStatus.ERROR)
                self.assertEqual(
                    [value.key for value in status.values], ['Offset (us)', 'Errors'])

    def test_recovery_clears_error_values(self):
        self.server.healthy = False
        self.check()
        self.server.healthy = True
        for status in self.check():
            self.assertEqual(status.level, DiagnosticStatus.OK)
            self.assertNotIn('Errors', [value.key for value in status.values])

    def test_socket_errors_are_reported(self):
        errors = [
            socket.gaierror(socket.EAI_NONAME, 'Name or service not known'),
            OSError(errno.ENETUNREACH, 'Network is unreachable'),
        ]
        for error in errors:
            with self.subTest(error=error):
                with mock.patch('ntplib.socket.getaddrinfo', side_effect=error):
                    for status in self.check():
                        self.assertEqual(status.level, DiagnosticStatus.ERROR)
                        self.assertIn(error.strerror, status.message)

        for status in self.check():
            self.assertEqual(status.level, DiagnosticStatus.OK)


if __name__ == '__main__':
    unittest.main()
