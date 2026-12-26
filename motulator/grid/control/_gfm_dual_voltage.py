"""Dual-voltage-forming control."""

from cmath import exp, phase
from dataclasses import dataclass
from math import pi, sqrt

from motulator.common.control._base import TimeSeries
from motulator.grid.control._base import Measurements
from motulator.grid.control._common import CurrentLimiter, References
from motulator.grid.control._gfm_observer import (
    DisturbanceObserver,
    DisturbanceObserverOutputs,
    transform_to_v_c_coordinates,
)


# %%
@dataclass(kw_only=True)
class DualVoltageFormingFeedbacks(DisturbanceObserverOutputs):
    """Feedback signals for the control system in synchronous coordinates."""

    W_dc: float  # DC-bus energy (J) from the measured DC-bus voltage
    p_dis: float  # Estimated disturbance power (W)


class DisturbancePowerObserver:
    """
    Disturbance-power observer.

    The observer uses the energy balance of the DC-bus capacitor and the inductor
    [#Mou2025]_.

    """

    def __init__(self, L: float, alpha_o_dc: float) -> None:
        self.L = L
        self.alpha_o_dc = alpha_o_dc
        self.state: float | None = None  # Auxiliary state, initialized on first call

    def compute_output(self, W_dc: float, i_c: complex) -> float:
        """Compute the disturbance power estimate (W)."""
        W = W_dc + 0.75 * self.L * abs(i_c) ** 2
        if self.state is None:
            self.state = -self.alpha_o_dc * W
        return self.state + self.alpha_o_dc * W

    def update(self, T_s: float, u_g: complex, e_c: complex, p_dis: float) -> None:
        """Update the auxiliary state."""
        if self.state is not None:
            d_state = -1.5 / self.L * (u_g * e_c.conjugate()).real
            d_state -= self.alpha_o_dc * p_dis
            self.state += T_s * d_state


# %%
@dataclass(kw_only=True)
class DualVoltageFormingControllerCfg:
    """
    Dual-voltage-forming controller configuration.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.
    L : float
        Total inductance estimate (H).
    C_dc : float
        DC-bus capacitance estimate (F).
    R : float, optional
        Total series resistance estimate (Ω), defaults to 0.
    k_d : float | None, optional
        DC-bus power gain (V/W), defaults to `1/(1.5*i_max)`.
    alpha_dc : float, optional
        Approximate closed-loop bandwidth of the DC-bus energy control (rad/s), defaults
        to 2*pi*7.5.
    alpha_o : float, optional
        Observer bandwidth of the quasi-static converter voltage (rad/s), defaults to
        2*pi*100.
    alpha_o_dc : float, optional
        Observer bandwidth of the disturbance power (rad/s), defaults to 2*pi*60.
    k_v : float | None, optional
        Voltage control gain, defaults to `alpha_o/w_nom`.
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
    C_dc: float
    R: float = 0.0
    k_d: float | None = None
    alpha_dc: float = 2 * pi * 7.5
    alpha_o: float = 2 * pi * 100
    alpha_o_dc: float = 2 * pi * 60
    k_v: float | None = None
    alpha_c: float = 2 * pi * 400
    u_nom: float = sqrt(2 / 3) * 400
    w_nom: float = 2 * pi * 50
    T_s: float = 125e-6


class DualVoltageFormingController:
    """
    Dual-voltage-forming controller.

    This controller regulates both the DC-bus voltage and the converter output voltage
    magnitude [#Mou2025]_, extending `ObserverBasedGridFormingController` [#Nur2024]_. A
    second disturbance observer estimates the disturbance power, i.e., the external
    power fed to the DC bus minus the grid power and the resistive losses. The control
    law feeds this estimate forward, so that no cascaded DC-bus voltage controller is
    needed. Transparent current control is also implemented.

    Parameters
    ----------
    cfg : DualVoltageFormingControllerCfg
        Dual-voltage-forming control configuration.

    Notes
    -----
    The logged `ref.p_g` is the active-power reference
    `p_dis + p_g - alpha_dc*(W_dc_ref - W_dc)` of the equivalent grid-forming control
    law.

    References
    ----------
    .. [#Mou2025] Mourouvin, Nurminen, Hinkkanen, Routimo, "Direct DC-bus control for
       grid-forming converters: Toward the concept of dual-voltage-forming converters,"
       IEEE Trans. Power Electron., 2025, https://doi.org/10.1109/TPEL.2025.3537332

    """

    grid_forming = True
    dc_bus_forming = True
    k_comp = 1.5

    def __init__(self, cfg: DualVoltageFormingControllerCfg) -> None:
        self.cfg = cfg
        self.observer = DisturbanceObserver(
            u_nom=cfg.u_nom,
            w_nom=cfg.w_nom,
            L=cfg.L,
            alpha_o=cfg.alpha_o,
            T_s=cfg.T_s,
            R=cfg.R,
        )
        self.power_observer = DisturbancePowerObserver(cfg.L, cfg.alpha_o_dc)
        self.current_limiter = CurrentLimiter(cfg.i_max)
        self.C_dc = cfg.C_dc
        self.k_d = 1 / (1.5 * cfg.i_max) if cfg.k_d is None else cfg.k_d
        self.alpha_dc = cfg.alpha_dc
        self.k_w = cfg.alpha_dc * self.k_d  # DC-bus energy gain
        self.k_v = cfg.alpha_o / cfg.w_nom if cfg.k_v is None else cfg.k_v
        self.k_c = cfg.alpha_c * cfg.L  # Current control gain
        self.T_s = cfg.T_s

    def get_feedback(
        self, u_c_ab: complex, meas: Measurements
    ) -> DualVoltageFormingFeedbacks:
        """Get the feedback signals."""
        out = self.observer.compute_output(u_c_ab, meas)
        W_dc = 0.5 * self.C_dc * meas.u_dc**2
        p_dis = self.power_observer.compute_output(W_dc, out.i_c)
        return DualVoltageFormingFeedbacks(**vars(out), W_dc=W_dc, p_dis=p_dis)

    def compute_output(
        self, u_dc_ref: float, v_c_ref: float, fbk: DualVoltageFormingFeedbacks
    ) -> References:
        """Compute references."""
        ref = References(T_s=self.T_s, v_c=v_c_ref)
        W_dc_ref = 0.5 * self.C_dc * u_dc_ref**2
        # Equivalent active-power reference, for logging only
        ref.p_g = fbk.p_g + fbk.p_dis - self.alpha_dc * (W_dc_ref - fbk.W_dc)

        # Complex gains, aligned with the quasi-static converter voltage
        exp_j_theta = exp(1j * phase(fbk.v_c))
        k_d = exp_j_theta * self.k_d
        k_w = exp_j_theta * self.k_w
        k_v = exp_j_theta * (1.0 - 1j * self.k_v)

        # Feedback correction
        e_c = (
            k_d * fbk.p_dis
            - k_w * (W_dc_ref - fbk.W_dc)
            + k_v * (ref.v_c - abs(fbk.v_c))
        )

        # Transparent current limitation
        ref.i_c = fbk.i_c + e_c / self.k_c
        ref.i_c = self.current_limiter(ref.i_c)
        e_c = self.k_c * (ref.i_c - fbk.i_c)

        # Voltage reference
        ref.u_c = e_c + fbk.v_c + self.cfg.R * fbk.i_c
        return ref

    def compute_standby_output(self, fbk: DualVoltageFormingFeedbacks) -> References:
        """Compute references while the gates are blocked."""
        # The voltage reference equals the estimated quasi-static converter voltage
        ref = References(T_s=self.T_s, p_g=fbk.p_g, v_c=abs(fbk.v_c), i_c=fbk.i_c)
        ref.u_c = fbk.v_c + self.cfg.R * fbk.i_c
        return ref

    def update(self, ref: References, fbk: DualVoltageFormingFeedbacks) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        # The realized feedback correction, including the current and voltage
        # limitations. The realized voltage is averaged over the ongoing sampling period
        # in the observer coordinates, i.e., rotated by half a sampling period.
        u_c = fbk.u_c_zoh * exp(-0.5j * fbk.w_c * ref.T_s)
        e_c = u_c - fbk.v_c - self.cfg.R * fbk.i_c
        self.power_observer.update(ref.T_s, fbk.u_g, e_c, fbk.p_dis)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        transform_to_v_c_coordinates(ts)
