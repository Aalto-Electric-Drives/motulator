"""Single-axis tests for standstill identification of electric machines."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import cos, pi
from typing import Any

import numpy as np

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

    The current controller is held, and the sinusoidal voltage is added to the DC
    voltage of the preceding current step. The period is rounded to an integer number of
    sampling periods.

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

    This controller runs the steps along the axis at the angle `theta` in stationary
    coordinates. In the current steps, the current is controlled by a PI controller,
    which is tuned using a rough estimate of the inductance, and the current of the
    perpendicular axis is controlled to zero. For an induction machine, the steps are
    the tests of the standstill identification method [#Mol2021]_. The results are
    computed afterwards, see `get_dc_step_data`, `get_flux_integration_data`, and
    `get_impedance_data`.

    Parameters
    ----------
    steps : Sequence[CurrentStep | SinusoidalStep]
        Steps in the order they are run, the first one being a current step.
    L : float
        Rough estimate (H) of the inductance seen by the current control, e.g., the
        leakage inductance of an induction machine.
    alpha_c : float, optional
        Bandwidth (rad/s) of the current control, defaults to 2*pi*50.
    theta : float, optional
        Angle (rad) of the axis of the tests in stationary coordinates, defaults to 0.
    T_s : float, optional
        Sampling period (s), defaults to 250e-6.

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
        theta: float = 0.0,
        T_s: float = 250e-6,
    ) -> None:
        if not steps or not isinstance(steps[0], CurrentStep):
            raise ValueError("The first step must be a current step")
        super().__init__(theta, T_s)
        self.steps = tuple(steps)
        self.L = L
        self.alpha_c = alpha_c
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
            ref.u_s = 0j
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


def _steps(index: np.ndarray, name: str = "Step") -> list[np.ndarray]:
    """Samples of each completed step, given the step index of each sample."""
    steps = [np.flatnonzero(index == n) for n in np.unique(index) if n >= 0]
    for n, k in enumerate(steps):
        if k[-1] + 1 == index.size:
            raise ValueError(f"{name} {n} was not completed")
    return steps


def _dc_values(
    u: np.ndarray, i: np.ndarray, i_ref: float, k: np.ndarray, n: int
) -> tuple[Any, Any]:
    """DC voltage and current of step `n`, the means over the second half of `k`."""
    k_2 = k[k.size // 2 :]
    u_dc, i_dc = np.mean(u[k_2]), np.mean(i[k_2])
    if not abs(i_dc - i_ref) <= 0.1 * abs(i_ref):
        raise ValueError(f"The current of step {n} did not reach its reference")
    return u_dc, i_dc


def _average_directions(results: list[tuple[float, Sequence[complex]]]) -> np.ndarray:
    """
    Average the results for each current magnitude in ascending order.

    The results are averaged over the steps of each direction and then over the
    directions, the signs of the results of the negative direction being reversed.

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
