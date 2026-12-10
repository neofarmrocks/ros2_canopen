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

"""The fake slave's stalled parameter in profile velocity: it follows, stalls and resumes.

stalled holds the slave's velocity at 0 whatever the target, as a motor
blocked by its load, while the drive stays enabled; released, the held target
runs again.
"""

import importlib
from pathlib import Path
import sys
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

CAN = "vcan_c402_stall"
PROFILE_VELOCITY = 3


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """axis_2 and axis_3 on the stock slave, axis_3 in velocity mode."""
    axis = bus.FakeSlave(2, CAN)
    axis_3 = bus.FakeSlave(3, CAN)
    nodes = bus.bus_description(
        CAN,
        {"axis_3": {"operation_mode": PROFILE_VELOCITY}},
        config="velocity_controllers.yaml",
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
        "axis_3_slave": axis_3,
    }


class TestStall(unittest.TestCase):
    """axis_3 driven by a velocity controller, its slave stalled then released."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_stall_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def axis_3_at(self, value: float) -> bool:
        """Whether axis_3's velocity reads value (± 0.01)."""
        velocity = self.bus.velocity("axis_3")
        return velocity is not None and abs(velocity - value) < 0.01

    def set_stalled(self, slave: str, stalled: bool) -> None:
        """Set the slave's stalled parameter and wait for the reply."""
        client = self.node.create_client(SetParameters, f"/{slave}/set_parameters")
        try:
            assert client.wait_for_service(timeout_sec=5), "no set_parameters service"
            value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=stalled)
            request = SetParameters.Request(
                parameters=[Parameter(name="stalled", value=value)],
            )
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
            result = future.result()
            assert result is not None, "no set_parameters reply"
            assert result.results[0].successful, result
        finally:
            self.node.destroy_client(client)

    def test_01_running_slave_follows(self) -> None:
        """A running slave runs at the commanded velocity."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 30)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        assert b.enable("axis_3", "velocity_mode"), b.state("axis_3")
        b.command_position("axis_3_controller", 0.78)
        assert b.wait_for(lambda: self.axis_3_at(0.78), 1.0), b.velocity("axis_3")

    def test_02_stall_stops_within_100ms(self, axis_3_slave: "bus.FakeSlave") -> None:
        """Stalled, the velocity falls to 0 while the command stays 0.78."""
        b = self.bus
        self.set_stalled(axis_3_slave.name, stalled=True)
        assert b.wait_for(lambda: self.axis_3_at(0.0), 0.1), b.velocity("axis_3")
        assert b.holds(lambda: self.axis_3_at(0.0), 0.5), b.velocity("axis_3")
        assert b.flag("axis_3", "enabled") is True, b.state("axis_3")

    def test_03_release_resumes(self, axis_3_slave: "bus.FakeSlave") -> None:
        """Released, the held target runs again."""
        b = self.bus
        self.set_stalled(axis_3_slave.name, stalled=False)
        assert b.wait_for(lambda: self.axis_3_at(0.78), 0.2), b.velocity("axis_3")
