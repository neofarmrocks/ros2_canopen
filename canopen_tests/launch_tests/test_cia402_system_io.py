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

"""An io station on Cia402System: channels over PDO, fallbacks while disarmed, re-arm.

station_io is a ProxyDriver with
io channels (config/io_bus.yml), exposed by Cia402System as a <gpio> and driven
by the stock gpio controller. cia401_loopback_slave_node loops each output back
on the input of the same number.
"""

import importlib
import math
from pathlib import Path
import sys
from typing import Protocol
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
bus = importlib.import_module("cia402_system_harness")

CAN = "vcan_c402_io"
IO = "station_io"
EDS = bus.FAKE_SLAVE_CONFIG / "cia401_slave.eds"
GPIO = (
    f'<gpio name="{IO}"><param name="node_id">5</param>'
    + "".join(f'<command_interface name="{n}"/>' for n in ("rearm", "valve", "brake", "setpoint"))
    + "".join(
        f'<state_interface name="{n}"/>'
        for n in ("present", "armed", "valve_echo", "brake_echo", "level")
    )
    + "</gpio>"
)


class Slave(Protocol):
    """cia402_system_harness.FakeSlave as the tests use it (loaded at run time)."""

    def unplug(self) -> None:
        """Cut the slave's power."""


def start_slave() -> Slave:
    """The loopback slave as node 5."""
    return bus.FakeSlave(5, CAN, executable="cia401_loopback_slave_node", eds=EDS)


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus of one io station, no joint."""
    bus.make_vcan(CAN)
    slave = start_slave()
    dcf = bus.generate_dcf(bus.CONFIG_DIR / "io_bus.yml", eds=(EDS,))
    nodes = bus.control_nodes(
        bus.system_urdf(CAN, dcf, joint_names=(), gpios=GPIO),
        config="io_controllers.yaml",
        controllers=("bus_gpio_controller",),
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "io_slave": slave,
    }


class TestIo(unittest.TestCase):
    """Channels follow commands while armed, fallbacks otherwise."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_io_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def reads(self, **expected: float) -> bool:
        """Spin until every named channel reads its expected value."""
        b = self.bus

        def matches() -> bool:
            values = {c: b.gpio_state(IO, c) for c in expected}
            return all(
                v is not None and v == pytest.approx(expected[c]) for c, v in values.items()
            )

        return b.wait_for(matches, 10)

    def flag(self, interface: str) -> bool | None:
        """Whether station_io/interface is set; None before the first message."""
        value = self.bus.gpio_state(IO, interface)
        return None if value is None else value > 0.5

    def test_01_outputs_reach_the_device_and_inputs_come_back(self) -> None:
        """Bits of two output bytes and a scaled analogue value make the round trip."""
        b = self.bus
        assert b.wait_active(["bus_gpio_controller"], 60), "controller not active"
        assert b.wait_for(lambda: self.flag("armed") is True, 30), b.gpio_group(IO)
        # Uncommanded outputs are at their fallback.
        assert self.reads(valve_echo=0, brake_echo=1), b.gpio_group(IO)
        b.set_gpios(IO, {"valve": 1.0, "brake": 0.0, "setpoint": 100.0})
        assert self.reads(valve_echo=1, brake_echo=0, level=100), b.gpio_group(IO)

    def test_02_a_rebooted_device_gets_its_fallbacks(self, io_slave: Slave) -> None:
        """Absent reads NaN; back, it is disarmed and its outputs are the fallbacks."""
        b = self.bus
        io_slave.unplug()
        assert b.wait_for(lambda: self.flag("present") is False, 5), b.gpio_group(IO)
        nan = b.wait_for(lambda: math.isnan(b.gpio_state(IO, "valve_echo") or 0.0), 2)
        assert nan, b.gpio_group(IO)
        start_slave()
        assert b.wait_for(lambda: self.flag("present") is True, 30), b.gpio_group(IO)
        assert self.flag("armed") is False, b.gpio_group(IO)
        # The commands of test_01 still stand, and are not applied; setpoint holds.
        assert self.reads(valve_echo=0, brake_echo=1, level=100), b.gpio_group(IO)
        assert b.holds(lambda: b.gpio_state(IO, "valve_echo") == 0, 1), b.gpio_group(IO)

    def test_03_rearm_gives_the_outputs_back_to_the_commands(self) -> None:
        """A re-arm edge arms the device; the standing commands apply again."""
        b = self.bus
        b.pulse(IO, "rearm")
        assert b.wait_for(lambda: self.flag("armed") is True, 5), b.gpio_group(IO)
        assert self.reads(valve_echo=1, brake_echo=0), b.gpio_group(IO)
