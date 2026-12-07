"""Single-axis tests for standstill identification of electric machines."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import cos, pi

import numpy as np

from motulator.common.control._base import TimeSeries
from motulator.common.control._controllers import ComplexPIController
from motulator.drive.commissioning._standstill_test import (
    StandstillTestController,
    StandstillTestFeedbacks,
)
from motulator.drive.control._common import References


# %%
@dataclass
class CurrentStep:
    """
    Step of the controlled DC current.

    Parameters
    ----------
    i_s : float
        Current reference (A) along the axis of the tests.
    t : float
        Duration (s).

    """

    i_s: float
    t: float


@dataclass
class SinusoidalStep:
    """
    Sinusoidal voltage superimposed on the DC voltage.

    The current controller is held, and the sinusoidal voltage is added to its integral
    state, i.e., to the DC voltage that keeps the current of the preceding current step.
    Unlike the controller output, the integral state filters the measurement noise. The
    period is rounded to an integer number of sampling periods.

    Parameters
    ----------
    f : float
        Frequency (Hz).
    u_1 : float
        Positive amplitude (V).
    N : int, optional
        Number of periods used for computing the phasors, defaults to 10.
    N_settle : int, optional
        Number of periods before them, defaults to 5.

    """

    f: float
    u_1: float
    N: int = 10
    N_settle: int = 5

    def __post_init__(self) -> None:
        if self.f <= 0 or self.u_1 <= 0 or self.N < 1 or self.N_settle < 0:
            raise ValueError("f, u_1, and N must be positive and N_settle nonnegative")


@dataclass
class SingleAxisTestReferences(References):
    """Reference signals of the single-axis tests."""

    step: int = -1  # Index of the ongoing step, -1 after the steps
    f: float = 0.0  # Frequency of the sinusoidal voltage, 0 if none
    dft: bool = False  # The sample is used for computing the phasors


# %%
class SingleAxisTestController(StandstillTestController):
    """
    Sequence of single-axis tests at standstill.

    This controller runs the steps along the axis of the tests at the angle `theta` in
    stationary coordinates. In the current steps, the current of the perpendicular axis
    is controlled to zero. For an induction machine, the steps are the tests of the
    standstill identification method [#Mol2021]_. The excitation of one axis produces no
    torque, so the rotor stays at standstill. For a synchronous machine, a current step
    moves a free rotor such that its d axis aligns with the axis of the tests (parking),
    and the DC voltages of current steps give the stator resistance [#Hin2017]_.

    The current is controlled by means of a PI controller, which is tuned using a rough
    estimate of the inductance. The bandwidth should be low to ensure stability. The
    integral of the current error over a current step is the change of the DC voltage
    divided by the integral gain, which keeps the error of the flux-integration test
    small. The reference signal `step` gives the ongoing step. For a sinusoidal step,
    `f` gives the realized frequency, and `dft` marks the samples of its last `N`
    periods. The characteristics are identified afterwards, see
    `get_flux_integration_data` and `get_impedance_data`.

    Parameters
    ----------
    steps : Sequence[CurrentStep | SinusoidalStep]
        Steps in the order they are run, the first one being a current step.
    L : float
        Rough estimate (H) of the inductance seen by the current control, e.g., the
        leakage inductance of an induction machine.
    alpha_c : float, optional
        Bandwidth (rad/s) of the current control, defaults to 2*pi*50.
    T_s : float, optional
        Sampling period (s), defaults to 250e-6.
    theta : float, optional
        Angle (rad) of the axis of the tests in stationary coordinates, defaults to 0.

    References
    ----------
    .. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill
       identification of an induction motor model including deep-bar and saturation
       characteristics," IEEE Trans. Ind. Appl., 2021,
       https://doi.org/10.1109/TIA.2021.3089458

    """

    def __init__(
        self,
        steps: Sequence[CurrentStep | SinusoidalStep],
        L: float,
        alpha_c: float = 2 * pi * 50,
        T_s: float = 250e-6,
        theta: float = 0.0,
    ) -> None:
        if not steps or not isinstance(steps[0], CurrentStep):
            raise ValueError("The first step must be a current step")
        super().__init__(T_s, theta)
        self.steps = tuple(steps)
        self.current_ctrl = ComplexPIController(k_p=2 * alpha_c * L, k_i=alpha_c**2 * L)
        self._n: int = 0  # Index of the ongoing step
        self._k: int = 0  # Index of the sample within the step
        self._i_ref: float = 0.0  # Current reference of the latest current step

    @property
    def done(self) -> bool:
        """All the steps have been completed."""
        return self._n == len(self.steps)

    @property
    def duration(self) -> float:
        """Duration (s) of the steps, including the sample that ends the last step."""
        return self.T_s * (1 + sum(self._samples(step)[1] for step in self.steps))

    def _samples(self, step: CurrentStep | SinusoidalStep) -> tuple[int, int]:
        """Samples per period (1 for a current step) and in the whole step."""
        if isinstance(step, CurrentStep):
            return 1, max(round(step.t / self.T_s), 1)
        n_per = max(round(1 / (step.f * self.T_s)), 2)
        return n_per, (step.N_settle + step.N) * n_per

    def compute_output(self, fbk: StandstillTestFeedbacks) -> SingleAxisTestReferences:
        """Compute the voltage reference."""
        ref = SingleAxisTestReferences(T_s=self.T_s)
        if self.done:
            return ref
        step = self.steps[self._n]
        ref.step = self._n
        if isinstance(step, CurrentStep):
            ref.i_s = complex(step.i_s)
            ref.u_s = self.current_ctrl.compute_output(ref.i_s, fbk.i_s)
        else:
            n_per = self._samples(step)[0]
            ref.i_s = complex(self._i_ref)
            ref.f = 1 / (n_per * self.T_s)
            ref.dft = self._k >= step.N_settle * n_per
            u_dc = self.current_ctrl.u_i  # DC voltage of the preceding current step
            ref.u_s = u_dc + step.u_1 * cos(2 * pi * self._k / n_per)
        return ref

    def update(
        self, ref: SingleAxisTestReferences, fbk: StandstillTestFeedbacks
    ) -> None:
        """Update the current controller in a current step and advance the steps."""
        if self.done:
            return
        step = self.steps[self._n]
        if isinstance(step, CurrentStep):
            self._i_ref = step.i_s
            self.current_ctrl.update(ref.T_s, ref.u_s_lim, 0.0)
        self._k += 1
        if self._k == self._samples(step)[1]:
            self._n, self._k = self._n + 1, 0


def _steps(ts: TimeSeries) -> list[np.ndarray]:
    """Samples of each completed step."""
    steps = [np.flatnonzero(ts.ref.step == n) for n in np.unique(ts.ref.step) if n >= 0]
    for n, k in enumerate(steps):
        if k[-1] + 1 == ts.ref.step.size:
            raise ValueError(f"Step {n} was not completed")
    return steps


def _average_directions(results: list[tuple[float, Sequence[complex]]]) -> np.ndarray:
    """
    Average the results of the steps for each current magnitude.

    Each item is the current reference of a step and its results, which change their
    signs with the current. The results are averaged over the steps of each direction
    and then over the directions, the signs of the negative results being reversed.
    Since an offset of the current measurement changes the results of both directions
    equally, steps in both directions mitigate its effect. The rows of the returned
    array are in the order of the current magnitudes.

    """
    groups: dict[float, tuple[list, list]] = {}
    for i_ref, values in results:
        groups.setdefault(abs(i_ref), ([], []))[int(i_ref < 0)].append(
            np.sign(i_ref) * np.asarray(values)
        )
    return np.array(
        [
            np.mean([np.mean(steps, axis=0) for steps in directions if steps], axis=0)
            for _, directions in sorted(groups.items())
        ]
    )
