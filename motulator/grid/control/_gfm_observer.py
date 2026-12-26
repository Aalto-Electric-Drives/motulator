"""Disturbance-observer-based grid-forming control."""

from cmath import exp, phase
from dataclasses import dataclass
from math import pi, sqrt

import numpy as np

from motulator.common.control._base import TimeSeries, rotate_coordinates
from motulator.common.utils._utils import clip, wrap
from motulator.grid.control._base import Measurements
from motulator.grid.control._common import CurrentLimiter, References


# %%
@dataclass(kw_only=True)
class DisturbanceObserverOutputs:
    """Feedback signals for the control system in synchronous coordinates."""

    i_c: complex  # Converter current
    u_c_zoh: complex  # Converter voltage averaged over the ongoing sampling period
    u_g: complex  # Grid voltage estimate
    v_c: complex  # Quasi-static converter voltage estimate
    p_g: float  # Active power
    q_g: float  # Reactive power
    w_c: float  # Angular speed of the coordinate system
    theta_c: float  # Coordinate system angle
    # Set by the control system
    u_dc: float = 0.0  # DC-bus voltage
    u_c: complex = 0j  # Average converter voltage of the previous and ongoing periods


class DisturbanceObserver:
    """
    Disturbance observer of the grid voltage, designed in discrete time.

    The observer operates in coordinates rotating at the nominal grid angular frequency,
    and its estimation-error pole is `exp(-alpha_o*T_s)`.

    """

    def __init__(
        self,
        u_nom: float,
        w_nom: float,
        L: float,
        alpha_o: float,
        T_s: float,
        R: float = 0.0,
    ) -> None:
        self.L: float = L
        self.R: float = R
        self.w_g: float = w_nom
        # Coefficients of the hold-equivalent model
        self.Phi = exp(-1j * w_nom * T_s)
        self.gamma_c = T_s * self.Phi / L
        self.gamma_g = (self.Phi - 1) / (1j * w_nom * L)
        self.k_o = (1 - exp(-alpha_o * T_s)) / self.gamma_g  # Observer gain
        # States: predicted grid voltage and converter current, and the angle
        self.u_g: complex = complex(u_nom)
        self.i_c: complex = 0j
        self.theta_c: float = 0.0

    def compute_output(
        self, u_c_ab: complex, meas: Measurements
    ) -> DisturbanceObserverOutputs:
        """Compute the feedback signals for the control system."""
        # Transform the current and the voltage into synchronous coordinates
        i_c = exp(-1j * self.theta_c) * meas.i_c_ab
        u_c_zoh = exp(-1j * self.theta_c) * u_c_ab

        # Correct the predicted grid-voltage estimate
        u_g = self.u_g + self.k_o * (i_c - self.i_c)

        # Complex power
        s_g = 1.5 * u_g * i_c.conjugate()

        return DisturbanceObserverOutputs(
            i_c=i_c,
            u_c_zoh=u_c_zoh,
            u_g=u_g,
            v_c=u_g + 1j * self.w_g * self.L * i_c,
            p_g=s_g.real,
            q_g=s_g.imag,
            w_c=self.w_g,
            theta_c=self.theta_c,
        )

    def update(self, T_s: float, out: DisturbanceObserverOutputs) -> None:
        """Update the states."""
        # Predict the current, the grid voltage being constant in these coordinates
        self.i_c = (
            self.Phi * out.i_c
            + self.gamma_c * out.u_c_zoh
            + self.gamma_g * (out.u_g + self.R * out.i_c)
        )
        self.u_g = out.u_g
        self.theta_c = wrap(self.theta_c + T_s * self.w_g)


# %%
@dataclass(kw_only=True)
class ObserverBasedGridFormingControllerCfg:
    """
    Disturbance-observer-based grid-forming controller configuration.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.
    L : float
        Total inductance estimate (H).
    R : float, optional
        Total series resistance estimate (Ω), defaults to 0.
    R_a : float | None, optional
        Active resistance (Ω), defaults to `0.25*u_nom/i_max`.
    k_v : float | None, optional
        Voltage control gain, defaults to `alpha_o/w_nom`.
    alpha_o : float, optional
        Observer bandwidth (rad/s), defaults to 2*pi*50.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*400.
    u_nom : float, optional
        Nominal grid voltage (V), line-to-neutral peak value, defaults to
        `sqrt(2/3)*400`.
    w_nom : float, optional
        Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    i_max: float
    L: float
    R: float = 0.0
    R_a: float | None = None
    k_v: float | None = None
    alpha_o: float = 2 * pi * 50
    alpha_c: float = 2 * pi * 400
    u_nom: float = sqrt(2 / 3) * 400
    w_nom: float = 2 * pi * 50
    T_s: float = 125e-6


class ObserverBasedGridFormingController:
    """
    Disturbance-observer-based grid-forming controller.

    This implements the grid-forming mode of the control method described in
    [#Nur2024]_, which is of the reference-feedforward power-synchronization type, see
    `PowerSynchronizationController`. Transparent current control is also implemented.
    The correction of the reactive current is applied first, and the rest of the current
    limit `i_max` is available for the active current. The active-power reference is
    limited accordingly, similarly to [#Maa2026]_, which helps to maintain synchronism
    during grid-voltage sags.

    Parameters
    ----------
    cfg : ObserverBasedGridFormingControllerCfg
        Grid-forming control configuration.

    References
    ----------
    .. [#Nur2024] Nurminen, Mourouvin, Hinkkanen, Kukkola, "Multifunctional grid-forming
       converter control based on a disturbance observer," IEEE Trans. Power Electron.,
       2024, https://doi.org/10.1109/TPEL.2024.3433503

    .. [#Maa2026] Määttä, Hinkkanen, Nurminen, Karaca, Mourouvin, Kukkola, Harnefors,
       "Disturbance-observer-based grid-forming control for unbalanced grids," 2026,
       https://arxiv.org/abs/2608.11857

    """

    grid_forming = True
    dc_bus_forming = False
    k_comp = 1.5

    def __init__(self, cfg: ObserverBasedGridFormingControllerCfg) -> None:
        self.cfg = cfg
        self.observer = DisturbanceObserver(
            u_nom=cfg.u_nom,
            w_nom=cfg.w_nom,
            L=cfg.L,
            alpha_o=cfg.alpha_o,
            T_s=cfg.T_s,
            R=cfg.R,
        )
        self.current_limiter = CurrentLimiter(cfg.i_max)
        self.R_a = 0.25 * cfg.u_nom / cfg.i_max if cfg.R_a is None else cfg.R_a
        self.k_v = cfg.alpha_o / cfg.w_nom if cfg.k_v is None else cfg.k_v
        self.k_c = cfg.alpha_c * cfg.L  # Current control gain
        self.T_s = cfg.T_s

    def get_feedback(
        self, u_c_ab: complex, meas: Measurements
    ) -> DisturbanceObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(
        self, p_g_ref: float, v_c_ref: float, fbk: DisturbanceObserverOutputs
    ) -> References:
        """Compute references."""
        ref = References(T_s=self.T_s, v_c=v_c_ref)

        # Transform the current to the coordinates aligned with v_c
        exp_j_theta = exp(1j * phase(fbk.v_c))
        i_c = exp_j_theta.conjugate() * fbk.i_c

        # Transparent current limitation, the reactive-current correction first
        e_v = ref.v_c - abs(fbk.v_c)
        i_c = self.current_limiter(i_c - 1j * self.k_v * e_v / self.k_c)

        # Limit the active-power reference to the rest of the current limit
        i_d_lim = sqrt(max(self.cfg.i_max**2 - i_c.imag**2, 0.0))
        p_max = 1.5 * abs(fbk.v_c) * i_d_lim
        ref.p_g = clip(p_g_ref, -p_max, p_max)

        # Active-current correction
        e_d = self.R_a / (1.5 * ref.v_c) * (ref.p_g - fbk.p_g) + e_v
        i_d = clip(i_c.real + e_d / self.k_c, -i_d_lim, i_d_lim)
        ref.i_c = exp_j_theta * complex(i_d, i_c.imag)

        # Voltage reference
        e_c = self.k_c * (ref.i_c - fbk.i_c)
        ref.u_c = e_c + fbk.v_c + self.cfg.R * fbk.i_c
        return ref

    def compute_standby_output(self, fbk: DisturbanceObserverOutputs) -> References:
        """Compute references while the gates are blocked."""
        # The voltage reference equals the estimated quasi-static converter voltage
        ref = References(T_s=self.T_s, p_g=fbk.p_g, v_c=abs(fbk.v_c), i_c=fbk.i_c)
        ref.u_c = fbk.v_c + self.cfg.R * fbk.i_c
        return ref

    def update(self, ref: References, fbk: DisturbanceObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        transform_to_v_c_coordinates(ts)


def transform_to_v_c_coordinates(ts: TimeSeries) -> None:
    """Transform the controller time series to the coordinates aligned with `v_c`."""
    rotate_coordinates(ts, np.angle(ts.fbk.v_c))
