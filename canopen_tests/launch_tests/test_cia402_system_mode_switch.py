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

"""A device with two modes: the command interface a controller claims selects it.

axis_3 has
the joint parameters position_mode 1 and velocity_mode 3, and takes a velocity
(axis_3_controller) or a position (axis_3_forward_controller). Switching controllers
switches the drive between profile velocity and profile position without
disabling it, waits for standstill, and never replays a command of the mode it
left.
"""

import importlib
from pathlib import Path
import sys
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
bus = importlib.import_module("cia402_system_harness")

CAN = "vcan_c402_mode"
PROFILE_POSITION, PROFILE_VELOCITY = 1, 3


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Both slaves running, axis_3 armed at boot with a position and a velocity mode."""
    axis = bus.FakeSlave(2, CAN)
    axis_3 = bus.FakeSlave(3, CAN)
    nodes = bus.bus_description(
        CAN,
        {"axis_3": {"arm_on_first_boot": True}},
        joint_params={
            "axis_3": {
                "position_mode": PROFILE_POSITION,
                "velocity_mode": PROFILE_VELOCITY,
            },
        },
        config="mode_switch_controllers.yaml",
        extra=("axis_3_forward_controller",),
        inactive=("axis_3_forward_controller",),
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
        "axis_3_slave": axis_3,
    }


class TestModeSwitch(unittest.TestCase):
    """axis_3 switched between its velocity and its position controller."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_mode_switch_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def axis_3_velocity(self, value: float) -> bool:
        """Whether axis_3's velocity reads value (± 0.01)."""
        velocity = self.bus.velocity("axis_3")
        return velocity is not None and abs(velocity - value) < 0.01

    def axis_3_still(self, start: float, duration: float) -> bool:
        """Whether axis_3's position stays at start (± 0.01) for duration seconds."""
        b = self.bus
        return b.holds(lambda: abs(b.position("axis_3") - start) < 0.01, duration)

    def test_01_claimed_velocity_runs_profile_velocity(self) -> None:
        """Position is the first mode; the velocity controller's claim selects mode 3."""
        b = self.bus
        assert b.wait_active(
            bus.CONTROLLERS, 60, inactive=("axis_3_forward_controller",)
        ), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 30)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        # rearm and init only: no mode service, the claim already selected it.
        assert b.trigger("axis_3", "rearm"), b.state("axis_3")
        assert b.trigger("axis_3", "init"), b.state("axis_3")
        b.command_position("axis_3_controller", 0.78)
        assert b.wait_for(lambda: self.axis_3_velocity(0.78), 2.0), b.velocity("axis_3")

    def test_02_two_claims_on_one_device_are_refused(self) -> None:
        """Its position cannot be claimed while its velocity is."""
        b = self.bus
        assert not b.switch(["axis_3_forward_controller"], []), "second claim accepted"
        assert b.holds(lambda: self.axis_3_velocity(0.78), 0.3), b.velocity("axis_3")

    def test_03_switch_to_position_stops_then_follows(self) -> None:
        """The switch keeps the drive enabled, stops it, then a position is followed."""
        b = self.bus
        switched = b.switch(["axis_3_forward_controller"], ["axis_3_controller"])
        assert switched, "switch refused"
        assert b.wait_for(lambda: self.axis_3_velocity(0.0), 2.0), b.velocity("axis_3")
        b.holds(lambda: True, 0.3)
        start = b.position("axis_3")
        assert start is not None
        assert self.axis_3_still(start, 0.5), (start, b.position("axis_3"))
        b.command_position("axis_3_forward_controller", start + 0.2)
        held = b.wait_for(lambda: abs(b.position("axis_3") - start - 0.2) < 0.01, 5)
        assert held, (start, b.position("axis_3"))

    def test_04_back_to_velocity_replays_nothing(self) -> None:
        """Back in mode 3 the device stays still until a new velocity command."""
        b = self.bus
        switched = b.switch(["axis_3_controller"], ["axis_3_forward_controller"])
        assert switched, "switch refused"
        b.holds(lambda: True, 0.3)
        start = b.position("axis_3")
        assert start is not None
        assert self.axis_3_still(start, 1.0), (start, b.position("axis_3"))
        b.command_position("axis_3_controller", -0.5)
        assert b.wait_for(lambda: self.axis_3_velocity(-0.5), 1.0), b.velocity("axis_3")
        b.command_position("axis_3_controller", 0.0)
        assert b.wait_for(lambda: self.axis_3_velocity(0.0), 1.0), b.velocity("axis_3")
