"""Continuous-time model for an output LC filter."""

from dataclasses import dataclass

import numpy as np

from motulator.common.model import ACPort, Subsystem


# %%
@dataclass
class LCFilterInputs:
    """Input variables."""

    u_c_ab: complex = 0j
    i_f_ab: complex = 0j


@dataclass
class LCFilterOutputs:
    """Output variables for interconnection."""

    i_c_ab: complex
    u_f_ab: complex


@dataclass
class LCFilterStates:
    """State variables."""

    i_c_ab: complex = 0j
    u_f_ab: complex = 0j


class LCFilter(Subsystem):
    """
    LC-filter model.

    Parameters
    ----------
    L_f : float
        Filter inductance (H).
    C_f : float
        Filter capacitance (F).
    R_f : float, optional
        Series resistance (Ω) of the inductor, defaults to 0.

    """

    def __init__(self, L_f: float, C_f: float, R_f: float = 0.0) -> None:
        self.L_f = L_f
        self.C_f = C_f
        self.R_f = R_f
        self.state: LCFilterStates = LCFilterStates()
        self.inp: LCFilterInputs = LCFilterInputs()
        self.out: LCFilterOutputs = LCFilterOutputs(
            self.state.i_c_ab, self.state.u_f_ab
        )

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        self.out.i_c_ab = self.state.i_c_ab
        self.out.u_f_ab = self.state.u_f_ab

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        state = self.state
        inp = self.inp

        d_i_c_ab = (inp.u_c_ab - state.u_f_ab - self.R_f * state.i_c_ab) / self.L_f
        d_u_f_ab = (state.i_c_ab - inp.i_f_ab) / self.C_f

        return [d_i_c_ab, d_u_f_ab]

    def compute_ac_port(self) -> ACPort:
        """Compute the AC port for a converter with blocked gates, see `ACPort`."""
        state = self.state
        e = state.u_f_ab + self.R_f * state.i_c_ab
        return ACPort(state.i_c_ab, e, np.eye(2) / self.L_f)
