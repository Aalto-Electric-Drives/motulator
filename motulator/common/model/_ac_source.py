"""Three-phase voltage source model."""

from collections.abc import Callable
from dataclasses import dataclass
from math import nan, pi, sqrt
from types import SimpleNamespace
from typing import Any

import numpy as np

from motulator.common.model._base import Subsystem
from motulator.common.utils._utils import get_value


@dataclass
class ThreePhaseSourceStates:
    """State variables."""

    theta_g: float = 0.0  # Angle (rad)


@dataclass
class ThreePhaseSourceOutputs:
    """Output variables."""

    e_g_ab: complex = complex(1)
    w_g: float = nan  # Angular frequency (rad/s)


class ThreePhaseSource(Subsystem):
    """
    Three-phase source model.

    The frequency, phase shift, and magnitude can be given either as constants or
    functions of time. An unbalanced source can be modeled by specifying a
    negative-sequence component.

    Parameters
    ----------
    w_g : float | Callable[[float], float], optional
        Angular frequency (rad/s), defaults to 2*pi*50.
    e_g : float | Callable[[float], float], optional
        Peak-valued magnitude (V) of the positive-sequence component, defaults to
        sqrt(2/3)*400.
    phi : float | Callable[[float], float], optional
        Phase shift (rad) of positive-sequence component, defaults to 0.
    e_g_neg : float | Callable[[float], float], optional
        Peak-valued magnitude (V) of the negative-sequence component, defaults to 0.
    phi_neg : float | Callable[[float], float], optional
        Phase shift (rad) of negative-sequence component, defaults to 0.

    """

    angles = frozenset({"theta_g"})

    def __init__(
        self,
        w_g: float | Callable[[float], float] = 2 * pi * 50,
        e_g: float | Callable[[float], float] = sqrt(2 / 3) * 400,
        phi: float | Callable[[float], float] = 0.0,
        e_g_neg: float | Callable[[float], float] = 0.0,
        phi_neg: float | Callable[[float], float] = 0.0,
    ) -> None:
        self.w_g = w_g
        self.e_g = e_g
        self.phi = phi
        self.e_g_neg = e_g_neg
        self.phi_neg = phi_neg
        self.inp = None
        self.state: ThreePhaseSourceStates = ThreePhaseSourceStates()
        self.out: ThreePhaseSourceOutputs = ThreePhaseSourceOutputs()

    def generate_space_vector(self, t: Any, exp_j_theta_g: Any) -> Any:
        """Generate the space vector in stationary coordinates."""
        e_g = get_value(self.e_g, t)
        phi = get_value(self.phi, t)
        e_g_neg = get_value(self.e_g_neg, t)
        phi_neg = get_value(self.phi_neg, t)
        e_g_ab = e_g * exp_j_theta_g * np.exp(1j * phi)
        e_g_ab += e_g_neg * np.conj(exp_j_theta_g * np.exp(1j * phi_neg))
        return e_g_ab

    def set_outputs(self, t) -> None:
        """Set output variables."""
        exp_j_theta_g = np.exp(1j * self.state.theta_g)
        self.out.e_g_ab = self.generate_space_vector(t, exp_j_theta_g)
        self.out.w_g = get_value(self.w_g, t)

    def rhs(self, t) -> list[complex]:
        """Compute the state derivative."""
        return [self.out.w_g]

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add derived signals to the time series."""
        ts.exp_j_theta_g = np.exp(1j * ts.theta_g)
