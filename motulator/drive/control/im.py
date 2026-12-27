"""Controls for induction machine drives."""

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
from motulator.drive.control._im_current_vector import (
    CurrentController,
    CurrentReferenceGenerator,
    CurrentVectorController,
    DiscreteCurrentController,
)
from motulator.drive.control._im_flux_vector import (
    FluxReferenceGenerator,
    FluxTorqueController,
    FluxVectorController,
    ObserverBasedVHzController,
)
from motulator.drive.control._im_observers import (
    FluxObserver,
    ObserverOutputs,
    SpeedFluxObserver,
    StatorResistanceAdaptation,
)
from motulator.drive.control._im_open_loop_vhz import (
    OpenLoopVHzController,
    OpenLoopVHzFeedbacks,
)
from motulator.drive.utils._parameters import (
    BaseInductionMachineControlPars,
    InductionMachineInvGammaPars,
    InductionMachinePars,
)

__all__ = [
    "BaseCurrentReferenceGenerator",
    "BaseFluxReferenceGenerator",
    "BaseInductionMachineControlPars",
    "ControlLaw",
    "CurrentController",
    "CurrentReferenceGenerator",
    "CurrentVectorController",
    "DiscreteCurrentController",
    "DriveControlSystem",
    "Feedbacks",
    "FluxObserver",
    "FluxReferenceGenerator",
    "FluxTorqueController",
    "FluxTorqueControllerBase",
    "FluxTorqueFeedbacks",
    "FluxVectorController",
    "InductionMachineInvGammaPars",
    "InductionMachinePars",
    "InverterNonlinearity",
    "Measurements",
    "Observer",
    "ObserverBasedVHzController",
    "ObserverOutputs",
    "OpenLoopVHzController",
    "OpenLoopVHzFeedbacks",
    "PIController",
    "PWM",
    "References",
    "SpeedController",
    "SpeedFluxObserver",
    "SpeedObserver",
    "StatorResistanceAdaptation",
    "VHzControlSystem",
    "VHzController",
    "VectorControlSystem",
    "VectorController",
]
