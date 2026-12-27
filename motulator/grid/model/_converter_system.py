"""Continuous-time grid converter system model."""

from dataclasses import dataclass, field

from motulator.common.model._base import Converter, Model, Subsystem
from motulator.common.model._converter import DCBus
from motulator.common.model._sensor import Sensor
from motulator.common.utils._utils import complex2abc, complex2line


# %%
@dataclass
class GridConverterSensors:
    """
    Sensors of a grid converter system, ideal by default, see `Sensor`.

    Parameters
    ----------
    i_c : Sensor, optional
        Converter phase-current sensors. Their conversion defaults to `complex2abc`.
    u_g : Sensor, optional
        Sensors of the line-to-line voltages `u_ab` and `u_bc` at the point of common
        coupling. Their conversion defaults to `complex2line`.
    u_dc : Sensor, optional
        DC-bus voltage sensor.

    """

    i_c: Sensor = field(default_factory=Sensor)
    u_g: Sensor = field(default_factory=Sensor)
    u_dc: Sensor = field(default_factory=Sensor)

    def __post_init__(self) -> None:
        if self.i_c.convert is None:
            self.i_c.convert = complex2abc
        if self.u_g.convert is None:
            self.u_g.convert = complex2line


# %%
class GridConverterSystem[C: Converter, Filter: Subsystem, Source: Subsystem](Model[C]):
    """
    Continuous-time model for grid-converter systems.

    The converter is connected to the grid through the AC filter. The parts can be any
    subsystems with the signals given below. The diodes of the converter and a DC bus
    have further requirements, see `Converter`.

    Parameters
    ----------
    converter : Converter
        Converter model, e.g., `VoltageSourceConverter` or `DiodeBridge`. Its input is
        the converter current `i_c_ab`, and its outputs are the converter voltage
        `u_c_ab` and the DC-bus voltage `u_dc`.
    ac_filter : Subsystem
        AC filter model, e.g., `LFilter` or `LCLFilter`. Its inputs are the converter
        voltage `u_c_ab` and the source voltage `e_g_ab`, and its outputs are the
        converter current `i_c_ab` and the voltage `u_g_ab` at the point of common
        coupling.
    ac_source : Subsystem
        Three-phase voltage source, e.g., `ThreePhaseSource`. Its output is the source
        voltage `e_g_ab`.
    dc_bus : DCBus, optional
        DC bus feeding the converter, which can be shared with other models (e.g., with
        a drive), see `CompositeModel`. Defaults to None, in which case the converter
        has a constant DC-bus voltage.
    sensors : GridConverterSensors, optional
        Sensors, which the control system samples, defaults to ideal sensors. They are
        the subsystems `i_c_sensor`, `u_g_sensor`, and `u_dc_sensor` of the model,
        connected to the signals they measure.

    """

    def __init__(
        self,
        converter: C,
        ac_filter: Filter,
        ac_source: Source,
        dc_bus: DCBus | None = None,
        sensors: GridConverterSensors | None = None,
    ) -> None:
        self.ac_filter = ac_filter
        self.ac_source = ac_source
        self.sensors = GridConverterSensors() if sensors is None else sensors
        connections = {
            ("converter", "i_c_ab"): ("ac_filter", "i_c_ab"),
            ("ac_filter", "u_c_ab"): ("converter", "u_c_ab"),
            ("ac_filter", "e_g_ab"): ("ac_source", "e_g_ab"),
            ("i_c_sensor", "x"): ("ac_filter", "i_c_ab"),
            ("u_g_sensor", "x"): ("ac_filter", "u_g_ab"),
            ("u_dc_sensor", "x"): ("converter", "u_dc"),
        }
        subsystems: dict[str, Subsystem] = {
            "converter": converter,
            "ac_filter": ac_filter,
            "ac_source": ac_source,
            "i_c_sensor": self.sensors.i_c,
            "u_g_sensor": self.sensors.u_g,
            "u_dc_sensor": self.sensors.u_dc,
        }
        converter.ac_load = ac_filter
        super().__init__(converter, subsystems, connections, dc_bus=dc_bus)
