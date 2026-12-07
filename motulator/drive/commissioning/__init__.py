"""
Standstill self-commissioning of machine drives.

The control system `StandstillTestControlSystem` runs a controller of the tests, which
excites the machine at standstill, while the voltages and the currents are logged.
`PulseTestController` runs the bipolar voltage pulse tests of synchronous machines,
and `SingleAxisTestController` runs single-axis current steps and sinusoidal steps,
e.g., the tests of induction machines. The parameters are fitted to the logged data
afterwards.

"""

from motulator.drive.commissioning._converter_identification import (
    ConverterVoltageError,
    DCStepData,
    fit_converter_voltage_error,
    get_dc_step_data,
)
from motulator.drive.commissioning._converter_plot_identification import (
    plot_converter_voltage_error,
)
from motulator.drive.commissioning._im_identification import (
    FluxIntegrationData,
    ImpedanceData,
    LeakageData,
    fit_rotor_impedance,
    fit_stator_inductance,
    fit_stator_resistance,
    get_flux_integration_data,
    get_impedance_data,
    get_leakage_data,
    rotor_branch_impedance,
)
from motulator.drive.commissioning._im_plot_identification import (
    plot_leakage_inductance,
    plot_rotor_impedance,
    plot_single_axis_tests,
    plot_stator_inductance,
)
from motulator.drive.commissioning._single_axis_test import (
    CurrentStep,
    SingleAxisTestController,
    SingleAxisTestReferences,
    SinusoidalStep,
)
from motulator.drive.commissioning._sm_identification import (
    PulseTestData,
    estimate_d_axis,
    fit_pmsyrm_saturation_model,
    fit_saturation_model,
    get_pulse_test_data,
    resolve_pm_polarity,
)
from motulator.drive.commissioning._sm_plot_identification import (
    plot_flux_map_comparison,
    plot_pulse_tests,
)
from motulator.drive.commissioning._sm_pulse_test import (
    PulseTest,
    PulseTestController,
    PulseTestReferences,
)
from motulator.drive.commissioning._standstill_test import (
    StandstillTestController,
    StandstillTestControlSystem,
    StandstillTestFeedbacks,
)

__all__ = [
    "ConverterVoltageError",
    "CurrentStep",
    "DCStepData",
    "FluxIntegrationData",
    "ImpedanceData",
    "LeakageData",
    "PulseTest",
    "PulseTestController",
    "PulseTestData",
    "PulseTestReferences",
    "SingleAxisTestController",
    "SingleAxisTestReferences",
    "SinusoidalStep",
    "StandstillTestControlSystem",
    "StandstillTestController",
    "StandstillTestFeedbacks",
    "estimate_d_axis",
    "fit_converter_voltage_error",
    "fit_pmsyrm_saturation_model",
    "fit_rotor_impedance",
    "fit_saturation_model",
    "fit_stator_inductance",
    "fit_stator_resistance",
    "get_dc_step_data",
    "get_flux_integration_data",
    "get_impedance_data",
    "get_leakage_data",
    "get_pulse_test_data",
    "plot_converter_voltage_error",
    "plot_flux_map_comparison",
    "plot_leakage_inductance",
    "plot_pulse_tests",
    "plot_rotor_impedance",
    "plot_single_axis_tests",
    "plot_stator_inductance",
    "resolve_pm_polarity",
    "rotor_branch_impedance",
]
