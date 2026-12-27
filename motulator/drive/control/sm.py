"""Controls for synchronous machine drives."""

from motulator.common.control._base import ControlLaw
from motulator.common.control._pwm import PWM, InverterNonlinearity
from motulator.drive.control._base import (
    BaseCurrentReferenceGenerator,
    BaseFluxReferenceGenerator,
    DriveControlSystem,
    Feedbacks,
    Measurements,
    Observer,
    VectorController,
    VectorControlSystem,
    VHzController,
    VHzControlSystem,
)
from motulator.drive.control._common import (
    FluxTorqueControllerBase,
    FluxTorqueFeedbacks,
    PIController,
    References,
    SpeedController,
    SpeedObserver,
)
from motulator.drive.control._sm_current_vector import (
    CurrentController,
    CurrentVectorController,
    DiscreteCurrentController,
)
from motulator.drive.control._sm_flux_vector import (
    FluxTorqueController,
    FluxVectorController,
    ObserverBasedVHzController,
)
from motulator.drive.control._sm_observers import (
    FluxObserver,
    ObserverOutputs,
    SpeedFluxObserver,
)
from motulator.drive.control._sm_reference_gen import (
    ReferenceGenerator,
    ReferenceGeneratorBase,
    ReferenceGeneratorOnline,
)
from motulator.drive.control._sm_signal_inj import SignalInjectionObserver
from motulator.drive.utils._parameters import (
    BaseSynchronousMachineControlPars,
    SaturatedSynchronousMachinePars,
    SynchronousMachinePars,
)

__all__ = [
    "BaseCurrentReferenceGenerator",
    "BaseFluxReferenceGenerator",
    "BaseSynchronousMachineControlPars",
    "ControlLaw",
    "CurrentController",
    "CurrentVectorController",
    "DiscreteCurrentController",
    "DriveControlSystem",
    "Feedbacks",
    "FluxObserver",
    "FluxTorqueController",
    "FluxTorqueControllerBase",
    "FluxTorqueFeedbacks",
    "FluxVectorController",
    "InverterNonlinearity",
    "Measurements",
    "Observer",
    "ObserverBasedVHzController",
    "ObserverOutputs",
    "PIController",
    "PWM",
    "ReferenceGenerator",
    "ReferenceGeneratorBase",
    "ReferenceGeneratorOnline",
    "References",
    "SaturatedSynchronousMachinePars",
    "SignalInjectionObserver",
    "SpeedController",
    "SpeedFluxObserver",
    "SpeedObserver",
    "SynchronousMachinePars",
    "VHzControlSystem",
    "VHzController",
    "VectorControlSystem",
    "VectorController",
]
