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

"""The fault state interface of a drive already in Fault when the bus starts.

Such a drive sends no EMCY: the driver reads its fault code by SDO, 0x603F,
or a manufacturer object (fault_code_object) for fault_code_from:
emcy_manufacturer. Only a read that fails, or none answered, leaves 0x1000, the generic error.
An EMCY raised while the bus runs keeps naming the fault, and a fault reset
brings the state back to 0.
"""

from collections.abc import Callable
import importlib
from pathlib import Path
import socket
import struct
import sys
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

CAN = "vcan_c402_fault"
CIA_CODE = 0x8100  # left by the bus before, no EMCY
GENERIC = 0x1000
MANUFACTURER_CODE = 0x2025  # in 0x2001, with 0x1000 in 0x603F
EMCY_CODE = 0x2310
SILENT_CODE = 0x5530  # in 0x603F of a slave whose SDO server is silent
SDO_REQUEST_AXIS_3 = 0x603


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """axis_2 in Fault (0x603F); axis_3 in Fault too, emcy_manufacturer, reads 0x2001."""
    axis = bus.FakeSlave(2, CAN, params={"fault_code": CIA_CODE})
    axis_3 = bus.FakeSlave(
        3, CAN, params={"fault_code": GENERIC, "manufacturer_fault_code": MANUFACTURER_CODE}
    )
    nodes = bus.bus_description(
        CAN,
        {"axis_3": {"fault_code_object": {"index": 0x2001, "sub_index": 0}}},
        joint_params={"axis_3": {"fault_code_from": "emcy_manufacturer", "fault_code_offset": 3}},
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
        "axis_3_slave": axis_3,
    }


def sdo_requests(duration: float, then: Callable[[], None]) -> list[tuple[int, bytes]]:
    """(DLC, data) of the master's SDO requests to axis_3 for duration seconds after then()."""
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
        s.setsockopt(
            socket.SOL_CAN_RAW,
            socket.CAN_RAW_FILTER,
            struct.pack("=II", SDO_REQUEST_AXIS_3, 0x7FF),
        )
        s.bind((CAN,))
        s.settimeout(0.1)
        then()
        frames = []
        end = time.monotonic() + duration
        while time.monotonic() < end:
            try:
                _, dlc, data = struct.unpack("=IB3x8s", s.recv(16))
            except TimeoutError:
                continue
            frames.append((dlc, data[:dlc]))
        return frames


class TestFaultCode(unittest.TestCase):
    """Fault codes read at boot, cleared by a reset, an EMCY's kept, reads unanswered."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_fault_code_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def fault(self, joint: str) -> float | None:
        """The fault state interface of joint; None before the first message."""
        return self.bus.state(joint).get("fault")

    def set_param(self, slave: str, name: str, value: int | bool) -> None:
        """Set an integer or bool parameter of a fake slave and wait for the reply."""
        client = self.node.create_client(SetParameters, f"/{slave}/set_parameters")
        try:
            assert client.wait_for_service(timeout_sec=5), "no set_parameters service"
            request = SetParameters.Request(
                parameters=[
                    Parameter(
                        name=name,
                        value=(
                            ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
                            if isinstance(value, bool)
                            else ParameterValue(
                                type=ParameterType.PARAMETER_INTEGER, integer_value=value
                            )
                        ),
                    )
                ],
            )
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
            result = future.result()
            assert result is not None, "no set_parameters reply"
            assert result.results[0].successful, result
        finally:
            self.node.destroy_client(client)

    def test_01_boot_fault_reads_0x603f(self) -> None:
        """A drive in Fault at boot, no EMCY: fault is 0x603F, not 0x1000."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: self.fault("axis_2") == CIA_CODE, 30)
        assert held, f"axis_2: {b.state('axis_2')}"

    def test_02_boot_fault_reads_the_manufacturer_object(self) -> None:
        """fault_code_from emcy_manufacturer: the manufacturer object, not 0x603F."""
        b = self.bus
        held = b.wait_for(lambda: self.fault("axis_3") == MANUFACTURER_CODE, 30)
        assert held, f"axis_3: {b.state('axis_3')}"

    def test_03_reset_clears_the_fault(self) -> None:
        """A fault reset brings fault back to 0."""
        b = self.bus
        assert b.enable("axis_2"), f"axis_2 not enabled: {b.state('axis_2')}"
        assert b.wait_for(lambda: self.fault("axis_2") == 0.0, 5), b.state("axis_2")

    def test_04_emcy_names_a_fault_raised_while_running(self, axis_slave: "bus.FakeSlave") -> None:
        """A fault raised with an EMCY while the bus runs reads the EMCY's code."""
        b = self.bus
        self.set_param(axis_slave.name, "emcy_fault", EMCY_CODE)
        # 0x603F reads 0 on that slave: an SDO code would show as 0x1000.
        assert b.wait_for(lambda: self.fault("axis_2") == EMCY_CODE, 5), b.state("axis_2")
        assert b.holds(lambda: self.fault("axis_2") == EMCY_CODE, 1), b.state("axis_2")

    def test_05_unanswered_read_reads_0x1000(self, axis_3_slave: "bus.FakeSlave") -> None:
        """A fault no EMCY names, its reads unanswered: 0x1000; requests in DLC 8."""
        b = self.bus
        assert b.enable("axis_3"), f"axis_3 not enabled: {b.state('axis_3')}"
        assert b.wait_for(lambda: self.fault("axis_3") == 0.0, 5), b.state("axis_3")
        self.set_param(axis_3_slave.name, "sdo_silent", True)

        def fault() -> None:
            self.set_param(axis_3_slave.name, "fault_code", SILENT_CODE)

        # The two reads, one after the other, and their 1 s timeouts.
        frames = sdo_requests(3, fault)
        assert b.wait_for(lambda: self.fault("axis_3") == GENERIC, 1), b.state("axis_3")
        assert b.holds(lambda: self.fault("axis_3") == GENERIC, 0.5), b.state("axis_3")
        assert b.flag("axis_3", "present") is True, b.state("axis_3")
        # Upload requests (ccs 2) of 0x603F:0 and 0x2001:0, index little endian;
        # then the master's aborts on the timeout.
        assert sorted(d[:4] for _, d in frames if d[0] == 0x40) == [
            b"\x40\x01\x20\x00",
            b"\x40\x3f\x60\x00",
        ], frames
        assert all(dlc == 8 for dlc, _ in frames), frames
