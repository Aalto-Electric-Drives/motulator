"""Disturbance-observer-based grid-forming control with sequence separation."""

from cmath import exp, phase
from cmath import sqrt as csqrt
from dataclasses import dataclass
from math import copysign, cos, nan, pi, sqrt

import numpy as np

from motulator.common.control._base import (
    TimeSeries,
    hold_equivalent,
    rotate_coordinates,
)
from motulator.common.utils._utils import wrap
from motulator.grid.control._base import Measurements
from motulator.grid.control._common import GridConverterPars, References


# %%
@dataclass
class SequenceReferences(References):
    """Reference signals, including the sequence components."""

    u_cp: complex = complex(nan, nan)  # Positive-sequence converter-voltage reference
    u_cn: complex = complex(nan, nan)  # Negative-sequence converter-voltage reference
    i_cp: complex = complex(nan, nan)  # Positive-sequence converter-current reference
    i_cn: complex = complex(nan, nan)  # Negative-sequence converter-current reference


def limit_sequence_currents(
    i_cp: complex, i_cn: complex, theta_c: float, i_max: float
) -> tuple[complex, complex]:
    """
    Limit the peak phase current of the sequence components to `i_max`.

    Both sequence components, in coordinates at the angle `theta_c`, are scaled by the
    same factor, which preserves the elliptical trajectory of the current vector.

    """
    # Peak phase current, using the angles in stationary coordinates
    phi = phase(i_cp) + phase(i_cn) + 2 * theta_c
    cos_max = max(cos(phi + 2 * pi * n / 3) for n in (-1, 0, 1))
    abs_i_cp, abs_i_cn = abs(i_cp), abs(i_cn)
    i_ph_max = sqrt(abs_i_cp**2 + abs_i_cn**2 + 2 * cos_max * abs_i_cp * abs_i_cn)
    gamma = i_max / max(i_max, i_ph_max)
    return gamma * i_cp, gamma * i_cn


class PowerReferenceLimiter:
    """
    Limit the active-power reference to a realizable level.

    The maximum active power is computed from the voltage reference and the currents,
    prioritizing the reactive current and the negative-sequence current, and it is
    low-pass filtered with the bandwidth `alpha_l`. The nominal voltage `u_nom` gives
    the initial limit.

    """

    def __init__(self, i_d_max: float, alpha_l: float, u_nom: float) -> None:
        self.i_d_max = i_d_max
        self.alpha_l = alpha_l
        self.p_max = 1.5 * u_nom * i_d_max

    def __call__(self, p_g_ref: float) -> float:
        return copysign(min(abs(p_g_ref), self.p_max), p_g_ref)

    def update(self, T_s: float, u_cp: complex, i_cp: complex, i_cn: complex) -> None:
        """Update the maximum active power from the voltage reference and currents."""
        # Of the current left by the negative sequence, the reactive current q/abs(u_cp)
        # is prioritized, and the rest gives the active-power limit
        i_max = max(self.i_d_max - abs(i_cn), 0.0)
        q = (u_cp * i_cp.conjugate()).imag
        p_max = 1.5 * sqrt(max((abs(u_cp) * i_max) ** 2 - q**2, 0.0))
        self.p_max += T_s * self.alpha_l * (p_max - self.p_max)


# %%
@dataclass(kw_only=True)
class SequenceObserverOutputs:
    """Feedback signals for the control system in synchronous coordinates."""

    i_c: complex  # Converter current
    i_cp: complex  # Positive-sequence converter current
    i_cn: complex  # Negative-sequence converter current
    i_f: complex  # Filtered current for the sequence separation
    u_c_zoh: complex  # Converter voltage averaged over the ongoing sampling period
    u_gp: complex  # Positive-sequence grid voltage estimate
    u_gn: complex  # Negative-sequence grid voltage estimate
    v_c: complex  # Quasi-static converter voltage estimate
    v_cp: complex  # Positive-sequence component of `v_c`
    v_cn: complex  # Negative-sequence component of `v_c`
    p_g: float  # Active power
    p_gp: float  # Active power of the positive sequence
    p_gn: float  # Active power of the negative sequence
    q_g: float  # Reactive power
    w_c: float  # Angular speed of the coordinate system
    theta_c: float  # Coordinate system angle
    u_dc: float  # DC-bus voltage
    # Realized converter voltage for the control laws (set by the control system)
    u_c: complex = complex(nan, nan)


class SequenceObserver:
    """
    Discrete-time disturbance observer of the grid-voltage sequence components.

    The observer also separates the converter current into its sequence components.

    """

    def __init__(
        self, par: GridConverterPars, w_o: float, zeta_o: float, T_s: float
    ) -> None:
        self.par = par
        self.w_g: float = par.w_nom
        # Coefficients of the hold-equivalent model
        self.Phi, Gamma = hold_equivalent(T_s, par.w_nom)
        self.Phi_n = self.Phi**2  # State transition of the negative sequence
        self.gamma_c = T_s * self.Phi / par.L
        self.gamma_p = -Gamma / par.L
        self.gamma_n = self.Phi * self.gamma_p
        # Continuous-time observer poles in synchronous coordinates
        d = w_o * csqrt(zeta_o**2 - 1)
        s_1 = -zeta_o * w_o + d - 1j * par.w_nom
        s_2 = -zeta_o * w_o - d - 1j * par.w_nom
        # Corresponding discrete-time poles
        z_1, z_2 = exp(s_1 * T_s), exp(s_2 * T_s)
        # Observer gains
        self.k_p = (1 - z_1) * (1 - z_2) / ((1 - self.Phi_n) * self.gamma_p)
        self.k_n = (
            (self.Phi_n - z_1) * (self.Phi_n - z_2) / ((self.Phi_n - 1) * self.gamma_n)
        )
        # Coefficients of the sequence-separation filter
        self.a_f = 2j * self.Phi_n / (1 + 1j - (1 - 1j) * self.Phi_n)
        self.b_f = (1 - self.a_f) / (1 + 1j)
        # States: predicted grid-voltage sequences and converter current, the filtered
        # current, and the angle
        self.u_gp: complex = complex(par.u_nom)
        self.u_gn: complex = 0j
        self.i_c: complex = 0j
        self.i_f: complex = 0j
        self.theta_c: float = 0.0

    def compute_output(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> SequenceObserverOutputs:
        """Compute the feedback signals for the control system."""
        # An unknown converter voltage (blocked gates) approximately equals the measured
        # PCC voltage once the current has decayed
        if u_c_ab is None:
            u_c_ab = meas.u_g_ab

        # Transform the current and the voltage into synchronous coordinates
        i_c = exp(-1j * self.theta_c) * meas.i_c_ab
        u_c_zoh = exp(-1j * self.theta_c) * u_c_ab

        # Correct the predicted grid-voltage estimates
        e_o = i_c - self.i_c
        u_gp = self.u_gp + self.k_p * e_o
        u_gn = self.u_gn + self.k_n * e_o

        # Quasi-static sequence components of the current and the converter voltage
        i_f = self.a_f * self.i_f + self.b_f * i_c
        i_cp = i_c / (1 + 1j) + 1j * i_f
        i_cn = i_c / (1 - 1j) - 1j * i_f
        v_cp = u_gp + 1j * self.w_g * self.par.L * i_cp
        v_cn = u_gn - 1j * self.w_g * self.par.L * i_cn

        # Complex power
        s_g = 1.5 * (u_gp + u_gn) * i_c.conjugate()

        return SequenceObserverOutputs(
            i_c=i_c,
            i_cp=i_cp,
            i_cn=i_cn,
            i_f=i_f,
            u_c_zoh=u_c_zoh,
            u_gp=u_gp,
            u_gn=u_gn,
            v_c=v_cp + v_cn,
            v_cp=v_cp,
            v_cn=v_cn,
            p_g=s_g.real,
            p_gp=1.5 * (u_gp * i_cp.conjugate()).real,
            p_gn=1.5 * (u_gn * i_cn.conjugate()).real,
            q_g=s_g.imag,
            w_c=self.w_g,
            theta_c=self.theta_c,
            u_dc=meas.u_dc,
        )

    def update(self, T_s: float, out: SequenceObserverOutputs) -> None:
        """Update the states."""
        # Predict the current and the grid-voltage sequences
        self.i_c = (
            self.Phi * out.i_c
            + self.gamma_c * out.u_c_zoh
            + self.gamma_p * out.u_gp
            + self.gamma_n * out.u_gn
        )
        self.u_gp = out.u_gp
        self.u_gn = self.Phi_n * out.u_gn
        self.i_f = out.i_f
        self.theta_c = wrap(self.theta_c + T_s * self.w_g)


# %%
class SequenceObserverBasedGridController:
    """
    Sequence-separated disturbance-observer-based grid-forming controller.

    This implements the grid-forming mode of the control method described in
    [#Maa2026]_, with transparent current control. The positive-sequence active power
    and converter-voltage magnitude are controlled, while the negative-sequence
    converter voltage is suppressed. The disturbance observer estimates the positive-
    and negative-sequence grid voltages. The active-power reference is limited to a
    realizable level, prioritizing the reactive and negative-sequence currents, and the
    sequence current references are limited such that the peak phase current does not
    exceed `i_max`.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters.
    i_max : float
        Maximum current (A), peak value.
    i_d_max : float
        Maximum active current (A), peak value, for the active-power reference
        limitation. It should be somewhat below `i_max`, e.g., 1.1 p.u. when `i_max` is
        1.3 p.u., so that the current limit is not reached in steady state.
    alpha_p : float, optional
        Power-control bandwidth (rad/s), defaults to 2*pi*50.
    alpha_v : float, optional
        Voltage-control bandwidth (rad/s), defaults to 2*pi*25.
    k_n : float, optional
        Negative-sequence voltage gain, defaults to 2.
    w_o : float, optional
        Observer natural frequency (rad/s), defaults to 2*pi*50.
    zeta_o : float, optional
        Observer damping ratio, defaults to 1.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*300.
    alpha_l : float, optional
        Power-limitation bandwidth (rad/s), defaults to 2*pi*50.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    Notes
    -----
    The controller compensates for the computational and zero-order-hold delays itself
    (`k_comp = 0`) by advancing the angle of the positive-sequence voltage reference by
    `1.5*w_nom*T_s` and retarding that of the negative sequence by the same angle.

    References
    ----------
    .. [#Maa2026] Määttä, Hinkkanen, Nurminen, Karaca, Mourouvin, Kukkola, Harnefors,
       "Disturbance-observer-based grid-forming control for unbalanced grids," 2026,
       https://arxiv.org/abs/2608.11857

    """

    grid_forming = True
    dc_bus_forming = False
    k_comp = 0.0

    def __init__(
        self,
        par: GridConverterPars,
        i_max: float,
        i_d_max: float,
        alpha_p: float = 2 * pi * 50,
        alpha_v: float = 2 * pi * 25,
        k_n: float = 2.0,
        w_o: float = 2 * pi * 50,
        zeta_o: float = 1.0,
        alpha_c: float = 2 * pi * 300,
        alpha_l: float = 2 * pi * 50,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
        self.i_max = i_max
        self.i_d_max = i_d_max
        self.alpha_p = alpha_p
        self.alpha_v = alpha_v
        self.k_n = k_n
        self.w_o = w_o
        self.zeta_o = zeta_o
        self.alpha_c = alpha_c
        self.alpha_l = alpha_l
        self.T_s = T_s
        self.observer = SequenceObserver(par, w_o, zeta_o, T_s)
        self.power_limiter = PowerReferenceLimiter(i_d_max, alpha_l, par.u_nom)
        self.k_c = alpha_c * par.L  # Current control gain
        # Angle advance of the positive sequence for the delay compensation
        self.exp_j_delay = exp(1.5j * par.w_nom * T_s)

    def get_feedback(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> SequenceObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(
        self, p_g_ref: float, v_c_ref: float, fbk: SequenceObserverOutputs
    ) -> SequenceReferences:
        """Compute references."""
        # Limit the active-power reference
        p_g_ref = self.power_limiter(p_g_ref)
        ref = SequenceReferences(T_s=self.T_s, p_g=p_g_ref, v_c=v_c_ref)

        # Complex gains for grid-forming mode
        exp_j_theta = exp(1j * phase(fbk.v_cp))
        k_p = exp_j_theta * (1 + 1j) * self.alpha_p * self.par.L / (1.5 * ref.v_c)
        k_v = exp_j_theta * 2 * self.alpha_v / self.par.w_nom

        # Feedback correction for grid-forming mode
        p_loss = 1.5 * self.par.R * abs(fbk.i_cp) ** 2
        e_cp = k_p * (ref.p_g + p_loss - fbk.p_gp) + k_v * (ref.v_c - abs(fbk.v_cp))
        e_cn = -1j * self.k_n * fbk.v_cn

        # Transparent current limitation
        ref.i_cp, ref.i_cn = limit_sequence_currents(
            fbk.i_cp + e_cp / self.k_c,
            fbk.i_cn + e_cn / self.k_c,
            fbk.theta_c,
            self.i_max,
        )
        ref.i_c = ref.i_cp + ref.i_cn

        # Voltage references, compensating for the delays of both sequences
        ref.u_cp = fbk.v_cp + self.k_c * (ref.i_cp - fbk.i_cp)
        ref.u_cn = fbk.v_cn + self.k_c * (ref.i_cn - fbk.i_cn)
        ref.u_c = self.exp_j_delay * ref.u_cp + self.exp_j_delay.conjugate() * ref.u_cn

        return ref

    def compute_standby_output(
        self, fbk: SequenceObserverOutputs
    ) -> SequenceReferences:
        """Compute references while the gates are blocked."""
        # The voltage references equal the estimated quasi-static converter voltages
        ref = SequenceReferences(
            T_s=self.T_s,
            p_g=fbk.p_g,
            v_c=abs(fbk.v_cp),
            i_c=fbk.i_c,
            i_cp=fbk.i_cp,
            i_cn=fbk.i_cn,
            u_cp=fbk.v_cp,
            u_cn=fbk.v_cn,
        )
        ref.u_c = self.exp_j_delay * ref.u_cp + self.exp_j_delay.conjugate() * ref.u_cn
        return ref

    def update(self, ref: SequenceReferences, fbk: SequenceObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.power_limiter.update(ref.T_s, ref.u_cp, fbk.i_cp, fbk.i_cn)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        # Transform to the coordinates aligned with v_cp
        rotate_coordinates(ts, np.angle(ts.fbk.v_cp))
