#    Copyright 2026 Les Fermes Debout
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

"""SyncedMotor402 homing on the current position, against home_in_place_slave_node.

The `~/home` service of Cia402DeviceController (COTargetDouble) starts it
and the `homing` state interface of Cia402System reads its result. axis_2_controller is
deactivated around each homing: a controller holding a finite command makes
the motor refuse it. axis_2 saves its parameters (0x1010:3) after an attained
homing.
"""

import importlib
from pathlib import Path
import socket
import struct
import sys
import threading
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
bus = importlib.import_module("cia402_system_harness")

CAN = "vcan_c402_home"
RUNNING, ATTAINED, ERROR, TIMEOUT, REFUSED = 1, 2, 3, 4, 5
HOMING_TIMEOUT = 2.0  # homing_timeout_cycles 200 at a 10 ms SYNC
# Expedited 4-byte SDO download of 0x1010:3 = "save", master to node 2.
SAVE_REQUEST = (0x602, bytes([0x23, 0x10, 0x10, 0x03]) + b"save")
HOMING = {"homing_method": 37, "homing_timeout_cycles": 200}


def sdo_requests(seconds: float, out: list) -> None:
    """Append (COB-ID, data) of the requests to node 2's SDO server for seconds."""
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
        s.setsockopt(
            socket.SOL_CAN_RAW,
            socket.CAN_RAW_FILTER,
            struct.pack("=II", 0x602, 0x7FF),
        )
        s.bind((CAN,))
        s.settimeout(0.1)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                cob_id, dlc, data = struct.unpack("=IB3x8s", s.recv(16))
            except TimeoutError:
                continue
            out.append((cob_id, data[:dlc]))


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """axis_2 on the home-in-place slave, axis_3 on the stock slave in velocity mode."""
    axis = bus.FakeSlave(2, CAN, executable="home_in_place_slave_node")
    axis_3 = bus.FakeSlave(3, CAN)
    nodes = bus.bus_description(
        CAN,
        {
            "axis_2": {**HOMING, "homing_save_cycles": 600},
            "axis_3": {**HOMING, "operation_mode": 3},
        },
        config="velocity_controllers.yaml",
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
        "axis_3_slave": axis_3,
    }


class TestHoming(unittest.TestCase):
    """axis_2 and axis_3 home through their device controllers."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_homing_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def axis_at(self, value: float) -> bool:
        """Whether axis_2's position reads value (± 0.001)."""
        position = self.bus.position("axis_2")
        return position is not None and abs(position - value) < 0.001

    def homing(self, joint: str) -> float | None:
        """Last homing result of joint (HomingResult)."""
        return self.bus.state(joint).get("homing")

    def set_outcome(self, outcome: str) -> None:
        """Set the axis slave's homing_outcome and wait for the reply."""
        client = self.node.create_client(
            SetParameters,
            "/fake_slave_2_" + CAN + "/set_parameters",
        )
        try:
            assert client.wait_for_service(timeout_sec=5), "no set_parameters service"
            value = ParameterValue(
                type=ParameterType.PARAMETER_STRING,
                string_value=outcome,
            )
            request = SetParameters.Request(
                parameters=[Parameter(name="homing_outcome", value=value)],
            )
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
            result = future.result()
            assert result is not None, "no set_parameters reply"
            assert result.results[0].successful, result
        finally:
            self.node.destroy_client(client)

    def home_axis(self, offset: float) -> float | None:
        """Home axis_2 with axis_2_controller released; return the homing result."""
        b = self.bus
        assert b.switch([], ["axis_2_controller"]), "deactivate failed"
        try:
            b.home("axis_2", offset)
        finally:
            assert b.switch(["axis_2_controller"], []), "activate failed"
        # The state interface follows at the next read().
        b.holds(lambda: True, 0.1)
        return self.homing("axis_2")

    def test_01_home_sets_the_offset(self) -> None:
        """From 0.5 under axis_2_controller, a home to 1.234 reads 1.234, then saves."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 30)
        assert held, f"axis_2 never present: {b.state('axis_2')}"
        assert b.enable("axis_2"), b.state("axis_2")
        b.command_position("axis_2_controller", 0.5)
        assert b.wait_for(lambda: self.axis_at(0.5), 2.0), b.position("axis_2")
        frames: list = []
        sniffer = threading.Thread(target=sdo_requests, args=(8.0, frames))
        sniffer.start()
        try:
            assert self.home_axis(1.234) == ATTAINED, b.state("axis_2")
        finally:
            sniffer.join()
        assert frames.count(SAVE_REQUEST) == 1, frames
        assert b.wait_for(lambda: self.axis_at(1.234), 1.0), b.position("axis_2")

    def test_02_error_bit(self) -> None:
        """Bit 13: error, the position unchanged, nothing saved."""
        b = self.bus
        self.set_outcome("error")
        try:
            frames: list = []
            sniffer = threading.Thread(target=sdo_requests, args=(3.0, frames))
            sniffer.start()
            try:
                assert self.home_axis(3.0) == ERROR, b.state("axis_2")
            finally:
                sniffer.join()
            assert SAVE_REQUEST not in frames, frames
            assert b.holds(lambda: self.axis_at(1.234), 0.5), b.position("axis_2")
        finally:
            self.set_outcome("attain")

    def test_03_silent_times_out(self) -> None:
        """No bit 12 or 13: timeout after homing_timeout_cycles, position unchanged."""
        b = self.bus
        self.set_outcome("silent")
        try:
            assert self.home_axis(3.0) == TIMEOUT, b.state("axis_2")
            assert b.holds(lambda: self.axis_at(1.234), 0.5), b.position("axis_2")
        finally:
            self.set_outcome("attain")

    def test_04_velocity_device_homes(self) -> None:
        """A velocity device under a controller that sent nothing homes."""
        b = self.bus
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        assert b.enable("axis_3", "velocity_mode"), b.state("axis_3")
        assert b.home("axis_3", 0.1), b.state("axis_3")
        attained = b.wait_for(lambda: self.homing("axis_3") == ATTAINED, 1.0)
        assert attained, b.state("axis_3")

    def test_05_axis_holds_after_homing(self) -> None:
        """After a home to 2.0 and a reactivated controller, the axis holds 2.0."""
        b = self.bus
        assert self.home_axis(2.0) == ATTAINED, b.state("axis_2")
        assert b.holds(lambda: self.axis_at(2.0), 1.0), b.position("axis_2")
        b.command_position("axis_2_controller", 2.1)
        assert b.wait_for(lambda: self.axis_at(2.1), 1.0), b.position("axis_2")

    def test_06_refused_while_commanded(self) -> None:
        """A home while axis_2_controller holds a finite command: refused, no move."""
        b = self.bus
        assert not b.home("axis_2", 5.0), b.state("axis_2")
        b.holds(lambda: True, 0.1)
        assert self.homing("axis_2") == REFUSED, b.state("axis_2")
        assert b.holds(lambda: self.axis_at(2.1), 0.5), b.position("axis_2")

    def test_07_command_held_across_homing_is_ignored(self) -> None:
        """A controller back mid-homing holding the old position: no move after."""
        b = self.bus
        old = b.position("axis_2")
        assert old is not None
        # silent keeps the homing pending (bit 4 held) until attain is set.
        self.set_outcome("silent")
        try:
            assert b.switch([], ["axis_2_controller"]), "deactivate failed"
            future = b.home_async("axis_2", 3.0)
            running = b.wait_for(lambda: self.homing("axis_2") == RUNNING, 1.0)
            assert running, b.state("axis_2")
            assert b.switch(["axis_2_controller"], []), "activate failed"
            b.command_position("axis_2_controller", old)
            assert b.holds(lambda: not future.done(), 0.2), b.state("axis_2")
        finally:
            self.set_outcome("attain")
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=HOMING_TIMEOUT)
        result = future.result()
        assert result is not None, "no answer from axis_2_device/home"
        assert result.success, b.state("axis_2")
        assert b.wait_for(lambda: self.axis_at(3.0), 1.0), b.position("axis_2")
        assert b.holds(lambda: self.axis_at(3.0), 1.0), b.position("axis_2")
