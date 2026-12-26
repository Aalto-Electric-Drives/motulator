"""
Continuous-time models for electric machines.

Peak-valued complex space vectors are used. Quantities in stator coordinates are marked
with ab and quantities in rotor coordinates are marked with dq.

"""

from cmath import exp
from collections.abc import Callable
from dataclasses import InitVar, dataclass, field
from types import SimpleNamespace
from typing import Any

import numpy as np

from motulator.common.model import ACPort, Subsystem
from motulator.common.model._ac_port import derivative, jacobian
from motulator.drive.utils._parameters import (
    BaseInductionMachinePars,
    BaseSynchronousMachinePars,
    CageImpedance,
)


# %%
def _compute_ac_port(
    current: Callable[[complex, complex], Any],
    psi_s_dq: complex,
    theta_m: float,
    w_m: float,
    R_s: float,
    d_i_s_dq: complex = 0j,
) -> ACPort:
    """
    Compute the AC port of a machine model in rotor coordinates, see `ACPort`.

    The stator current in rotor coordinates is ``current(psi_s_dq, exp_j_theta_m)``, the
    other states being constant, and `d_i_s_dq` is its rate of change due to the other
    states.

    """
    exp_j_theta_m = exp(1j * theta_m)
    i_s_dq = complex(current(psi_s_dq, exp_j_theta_m))

    def i_s_ab(d_psi_s_ab: complex) -> complex:
        """Stator current in stator coordinates after a stator flux step."""
        psi = psi_s_dq + d_psi_s_ab * exp_j_theta_m.conjugate()
        return complex(current(psi, exp_j_theta_m)) * exp_j_theta_m

    # Inverse incremental inductance in stator coordinates
    Y = jacobian(i_s_ab, 0j)
    # Current derivative at a constant stator flux linkage in rotor coordinates, i.e.,
    # at u_s = R_s*i_s + 1j*w_m*psi_s, due to the other states, the spatial harmonics,
    # and the rotation of the coordinates
    d_i_s_dq += derivative(lambda th: current(psi_s_dq, exp(1j * th)), theta_m, w_m)
    d_i_s_ab = (d_i_s_dq + 1j * w_m * i_s_dq) * exp_j_theta_m
    # The current derivative is Y @ (u_s - e), which gives the EMF e
    u = np.linalg.solve(Y, [d_i_s_ab.real, d_i_s_ab.imag])
    e_ab = (R_s * i_s_dq + 1j * w_m * psi_s_dq) * exp_j_theta_m - complex(u[0], u[1])
    return ACPort(i_s_dq * exp_j_theta_m, e_ab, Y)


def _add_derived_signals(ts: SimpleNamespace, n_p: int) -> None:
    """Add the electrical speed and the flux linkage in stator coordinates."""
    ts.exp_j_theta_m = np.exp(1j * ts.theta_m)
    ts.psi_s_ab = ts.exp_j_theta_m * ts.psi_s_dq
    ts.w_m = n_p * ts.w_M


# %%
@dataclass
class MachineInputs:
    """Machine inputs."""

    u_s_ab: complex = 0j
    w_M: float = 0.0  # Mechanical rotor speed (rad/s)


@dataclass
class InductionMachineOutputs:
    """Machine outputs."""

    i_s_ab: complex = 0j
    i_s_dq: complex = 0j
    i_r_dq: complex = 0j
    tau_M: float = 0.0


@dataclass
class InductionMachineStates:
    """State variables."""

    cage: InitVar[CageImpedance]
    psi_s_dq: complex = 0j
    psi_r_dq: complex = 0j
    theta_m: float = 0.0  # Electrical rotor angle (rad)
    psi_c: np.ndarray = field(init=False)  # Flux linkages of the cage inductances

    def __post_init__(self, cage: CageImpedance) -> None:
        self.psi_c = np.zeros(np.size(cage.L), dtype=complex)


class InductionMachine(Subsystem):
    """
    Induction machine model.

    The model consists of the stator resistance, the magnetic model, and the rotor cage,
    given by the parameters, e.g., `InductionMachinePars`. It is internally in rotor
    coordinates, and its interfaces are in stator coordinates. The rotor flux linkage
    `psi_r_dq` and the rotor current `i_r_dq` are scaled as in the parameters.

    Parameters
    ----------
    par : BaseInductionMachinePars
        Machine parameters.

    """

    # The stator current depends directly on the voltage through the core losses
    feedthrough = frozenset({"u_s_ab"})
    angles = frozenset({"theta_m"})

    def __init__(self, par: BaseInductionMachinePars) -> None:
        self.par = par
        self.cage = par.cage
        self.inp: MachineInputs = MachineInputs()
        self.state: InductionMachineStates = InductionMachineStates(self.cage)
        self.out: InductionMachineOutputs = InductionMachineOutputs()
        self.set_outputs(0.0)

    def _compute_outputs(
        self, psi_s_dq: Any, psi_r_dq: Any, u_s_ab: Any, exp_j_theta_m: Any
    ) -> tuple[Any, Any, Any, Any]:
        """Compute the currents and the torque."""
        par = self.par
        # Currents into the magnetic model, i.e., the core-loss current excluded
        i_s_dq, i_r_dq, tau_m = par.magnetic_map(psi_s_dq, psi_r_dq, exp_j_theta_m)
        if par.G_c:
            u_s_dq = u_s_ab * exp_j_theta_m.conjugate()
            i_s_dq = (i_s_dq + par.G_c * u_s_dq) / (1 + par.G_c * par.R_s)
        i_s_ab = i_s_dq * exp_j_theta_m
        tau_M = par.n_p * tau_m
        return i_s_dq, i_r_dq, i_s_ab, tau_M

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        out, state = self.out, self.state
        exp_j_theta_m = exp(1j * state.theta_m)
        out.i_s_dq, out.i_r_dq, out.i_s_ab, out.tau_M = self._compute_outputs(
            state.psi_s_dq, state.psi_r_dq, self.inp.u_s_ab, exp_j_theta_m
        )

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        state, inp, out, par = self.state, self.inp, self.out, self.par
        u_s_dq = inp.u_s_ab * exp(-1j * state.theta_m)
        w_m = par.n_p * inp.w_M
        d_psi_s_dq = u_s_dq - par.R_s * out.i_s_dq - 1j * w_m * state.psi_s_dq
        # The rotor winding is short-circuited, so only the cage impedance remains
        u_cage_dq, d_psi_c = self.cage.rhs(state.psi_c, out.i_r_dq)
        d_psi_r_dq = -u_cage_dq
        d_theta_m = w_m
        return [d_psi_s_dq, d_psi_r_dq, d_theta_m, *d_psi_c]

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add derived signals to the time series."""
        _add_derived_signals(ts, self.par.n_p)

    def compute_ac_port(self) -> ACPort:
        """Compute the AC port for a converter with blocked gates, see `ACPort`."""
        state, inp, par = self.state, self.inp, self.par
        if par.G_c:
            raise NotImplementedError("Gate blocking is not supported with core losses")
        theta_m = state.theta_m
        exp_j_theta_m = exp(1j * theta_m)
        psi_s_dq, psi_r_dq = state.psi_s_dq, state.psi_r_dq
        i_r_dq = complex(par.magnetic_map(psi_s_dq, psi_r_dq, exp_j_theta_m)[1])
        # Current derivative due to the rotor flux linkage, driven by the cage
        d_psi_r_dq = -self.cage.rhs(state.psi_c, i_r_dq)[0]
        d_i_s_dq = derivative(
            lambda psi: par.magnetic_map(psi_s_dq, psi, exp_j_theta_m)[0],
            psi_r_dq,
            d_psi_r_dq,
        )
        return _compute_ac_port(
            lambda psi, ej: par.magnetic_map(psi, psi_r_dq, ej)[0],
            psi_s_dq,
            theta_m,
            par.n_p * inp.w_M,
            par.R_s,
            d_i_s_dq,
        )


# %%
@dataclass
class SynchronousMachineOutputs:
    """Machine outputs."""

    i_s_ab: complex = 0j
    i_s_dq: complex = 0j
    tau_M: float = 0.0


@dataclass
class SynchronousMachineStates:
    """State variables."""

    par: InitVar[BaseSynchronousMachinePars]
    psi_s_dq: complex = 0j
    theta_m: float = 0.0  # Electrical rotor angle (rad)

    def __post_init__(self, par: BaseSynchronousMachinePars) -> None:
        self.psi_s_dq = complex(par.psi_f)


class SynchronousMachine(Subsystem):
    """
    Synchronous machine model.

    The model consists of the stator resistance and the magnetic model, given by the
    parameters, e.g., `SynchronousMachinePars`. It is internally in rotor coordinates,
    and its interfaces are in stator coordinates.

    Parameters
    ----------
    par : BaseSynchronousMachinePars
        Machine parameters.

    """

    # The stator current depends directly on the voltage through the core losses
    feedthrough = frozenset({"u_s_ab"})
    angles = frozenset({"theta_m"})

    def __init__(self, par: BaseSynchronousMachinePars) -> None:
        self.par = par
        self.inp: MachineInputs = MachineInputs()
        self.state: SynchronousMachineStates = SynchronousMachineStates(par)
        self.out: SynchronousMachineOutputs = SynchronousMachineOutputs()
        self.set_outputs(0.0)

    def _compute_outputs(
        self, psi_s_dq: Any, u_s_ab: Any, exp_j_theta_m: Any
    ) -> tuple[Any, Any, Any]:
        """Compute the current and the torque."""
        par = self.par
        # Current into the magnetic model, i.e., the core-loss current excluded
        i_s_dq, tau_m = par.magnetic_map(psi_s_dq, exp_j_theta_m)
        if par.G_c:
            u_s_dq = u_s_ab * exp_j_theta_m.conjugate()
            i_s_dq = (i_s_dq + par.G_c * u_s_dq) / (1 + par.G_c * par.R_s)
        i_s_ab = i_s_dq * exp_j_theta_m
        tau_M = par.n_p * tau_m
        return i_s_dq, i_s_ab, tau_M

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        out, state = self.out, self.state
        out.i_s_dq, out.i_s_ab, out.tau_M = self._compute_outputs(
            state.psi_s_dq, self.inp.u_s_ab, exp(1j * state.theta_m)
        )

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        state, inp, out, par = self.state, self.inp, self.out, self.par
        u_s_dq = inp.u_s_ab * exp(-1j * state.theta_m)
        w_m = par.n_p * inp.w_M
        d_psi_s_dq = u_s_dq - par.R_s * out.i_s_dq - 1j * w_m * state.psi_s_dq
        d_theta_m = w_m
        return [d_psi_s_dq, d_theta_m]

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add derived signals to the time series."""
        _add_derived_signals(ts, self.par.n_p)

    def compute_ac_port(self) -> ACPort:
        """Compute the AC port for a converter with blocked gates, see `ACPort`."""
        state, inp, par = self.state, self.inp, self.par
        if par.G_c:
            raise NotImplementedError("Gate blocking is not supported with core losses")
        return _compute_ac_port(
            lambda psi, ej: par.magnetic_map(psi, ej)[0],
            state.psi_s_dq,
            state.theta_m,
            par.n_p * inp.w_M,
            par.R_s,
        )
