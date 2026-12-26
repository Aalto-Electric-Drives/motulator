"""Continuous-time models for mechanical subsystems."""

from collections.abc import Callable
from dataclasses import dataclass
from math import nan
from types import SimpleNamespace

from motulator.common.model import Subsystem
from motulator.common.utils._utils import get_value


# %%
@dataclass
class MechanicsInputs:
    """Input variables."""

    tau_M: float = 0.0
    tau_L: float | Callable[[float], float] = 0.0


@dataclass
class MechanicsOutputs:
    """Output variables for interconnection."""

    theta_M: float  # Mechanical rotor angle (rad)
    w_M: float


@dataclass
class MechanicalSystemOutputs(MechanicsOutputs):
    """Output variables."""

    B_L: float = nan  # Friction coefficient (Nm/(rad/s))


@dataclass
class MechanicalSystemStates:
    """State variables."""

    theta_M: float = 0.0
    w_M: float = 0.0


class MechanicalSystem(Subsystem):
    """
    Stiff mechanical system.

    Parameters
    ----------
    J : float
        Total moment of inertia (kgm²).
    B_L : float | Callable[[float], float], optional
        Friction coefficient (Nm/(rad/s)), constant or a function of the rotor speed.
        For example, ``B_L = lambda w_M: k*abs(w_M)`` gives the quadratic load torque
        ``k*abs(w_M)*w_M``. Defaults to 0.

    """

    angles = frozenset({"theta_M"})

    def __init__(self, J: float, B_L: float | Callable[[float], float] = 0.0) -> None:
        self.inp: MechanicsInputs = MechanicsInputs()
        self.state: MechanicalSystemStates = MechanicalSystemStates()
        self.out: MechanicalSystemOutputs = MechanicalSystemOutputs(
            theta_M=self.state.theta_M, w_M=self.state.w_M
        )
        self.J = J
        self.B_L = B_L

    def set_external_load_torque(self, tau_L: float | Callable[[float], float]) -> None:
        """Set external load torque (Nm), constant or a function of time."""
        self.inp.tau_L = tau_L

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        out, state = self.out, self.state
        out.theta_M = state.theta_M
        out.w_M = state.w_M
        out.B_L = get_value(self.B_L, state.w_M)

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        state, inp = self.state, self.inp
        tau_L_tot = self.out.B_L * state.w_M + get_value(inp.tau_L, t)
        d_theta_M = state.w_M
        d_w_M = (inp.tau_M - tau_L_tot) / self.J
        return [d_theta_M, d_w_M]

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add the total load torque."""
        ts.tau_L_tot = ts.B_L * ts.w_M + ts.tau_L


# %%
@dataclass
class TwoMassMechanicalSystemOutputs(MechanicalSystemOutputs):
    """Output variables."""

    tau_S: float = nan  # Shaft torque (Nm)


@dataclass
class TwoMassMechanicalSystemStates:
    """State variables."""

    theta_M: float = 0.0
    w_M: float = 0.0
    w_L: float = 0.0
    theta_ML: float = 0.0


class TwoMassMechanicalSystem(Subsystem):
    """
    Two-mass mechanical system.

    Parameters
    ----------
    J_M : float
        Motor moment of inertia (kgm²).
    J_L : float
        Load moment of inertia (kgm²).
    K_S : float
        Shaft torsional stiffness (Nm/rad).
    C_S : float
        Shaft torsional damping (Nm/(rad/s)).
    B_L : float | Callable[[float], float], optional
        Friction coefficient (Nm/(rad/s)), constant or a function of the load speed. For
        example, ``B_L = lambda w_L: k*abs(w_L)`` gives the quadratic load torque
        ``k*abs(w_L)*w_L``. Defaults to 0.

    """

    angles = frozenset({"theta_M"})

    def __init__(
        self,
        J_M: float,
        J_L: float,
        K_S: float,
        C_S: float,
        B_L: float | Callable[[float], float] = 0.0,
    ) -> None:
        self.J_M = J_M
        self.J_L = J_L
        self.K_S = K_S
        self.C_S = C_S
        self.B_L = B_L
        self.state: TwoMassMechanicalSystemStates = TwoMassMechanicalSystemStates()
        self.inp: MechanicsInputs = MechanicsInputs()
        self.out: TwoMassMechanicalSystemOutputs = TwoMassMechanicalSystemOutputs(
            theta_M=self.state.theta_M, w_M=self.state.w_M
        )

    def set_external_load_torque(self, tau_L: float | Callable[[float], float]) -> None:
        """Set external load torque (Nm), constant or a function of time."""
        self.inp.tau_L = tau_L

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        out, state = self.out, self.state
        out.theta_M = state.theta_M
        out.w_M = state.w_M
        out.B_L = get_value(self.B_L, state.w_L)
        out.tau_S = self.K_S * state.theta_ML + self.C_S * (state.w_M - state.w_L)

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        state, inp, out = self.state, self.inp, self.out
        tau_L_tot = out.B_L * state.w_L + get_value(inp.tau_L, t)
        d_theta_M = state.w_M
        d_w_M = (inp.tau_M - out.tau_S) / self.J_M
        d_w_L = (out.tau_S - tau_L_tot) / self.J_L
        d_theta_ML = state.w_M - state.w_L
        return [d_theta_M, d_w_M, d_w_L, d_theta_ML]

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add the total load torque."""
        ts.tau_L_tot = ts.B_L * ts.w_L + ts.tau_L


# %%
@dataclass
class ExternalRotorSpeedStates:
    """State variables."""

    theta_M: float = 0.0


class ExternalRotorSpeed(Subsystem):
    """
    Externally given rotor speed.

    The rotor angle is integrated from the given speed. The electromagnetic torque is an
    input, as in the other mechanical systems, but it does not affect the speed.

    Parameters
    ----------
    w_M : float | Callable[[float], float], optional
        Rotor speed (rad/s), constant or a function of time, defaults to 0. It can be
        changed later through the attribute `w_M`.

    """

    angles = frozenset({"theta_M"})

    def __init__(self, w_M: float | Callable[[float], float] = 0.0) -> None:
        self.inp: MechanicsInputs = MechanicsInputs()
        self.state: ExternalRotorSpeedStates = ExternalRotorSpeedStates()
        self.out: MechanicsOutputs = MechanicsOutputs(theta_M=0.0, w_M=0.0)
        self.w_M = w_M
        self.set_outputs(0.0)

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        self.out.w_M = get_value(self.w_M, t)
        self.out.theta_M = self.state.theta_M

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        return [self.out.w_M]
