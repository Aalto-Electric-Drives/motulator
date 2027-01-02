"""Disturbance-observer-based control of grid converters."""

from cmath import exp, phase
from dataclasses import dataclass
from math import expm1, nan, pi, sqrt

import numpy as np

from motulator.common.control._base import (
    TimeSeries,
    check_sampling_period,
    hold_equivalent,
    rotate_coordinates,
)
from motulator.common.utils._utils import clip, wrap
from motulator.grid.control._base import GridControlLaw, Measurements, Observer
from motulator.grid.control._common import (
    GridConverterPars,
    References,
    get_current_ref,
    limit_current,
)


# %%
@dataclass(kw_only=True)
class DisturbanceObserverOutputs:
    """Feedback signals for the control system in the controller coordinates."""

    i_c: complex  # Converter current
    u_c_zoh: complex  # Converter voltage averaged over the ongoing sampling period
    u_g: complex  # Grid voltage estimate
    v_c: complex  # Quasi-static converter voltage estimate
    p_g: float  # Active power
    q_g: float  # Reactive power
    w_c: float  # Angular speed of the coordinate system
    theta_c: float  # Coordinate system angle
    u_dc: float  # DC-bus voltage
    p_dis: float = nan  # Disturbance power of the DC bus, NaN if not estimated
    # Realized converter voltage for the control laws (set by the control system)
    u_c: complex = complex(nan, nan)


class DisturbanceObserver:
    """
    Disturbance observer of the grid voltage.

    This is the discrete-time counterpart of the observer in [#Nur2024]_, in coordinates
    rotating at the nominal grid angular frequency. The grid-voltage estimate is
    corrected by the prediction error of the converter current, and the pole of the
    estimation-error dynamics is `exp(-alpha_o*T_s)`, see
    :doc:`/control/grid/grid-forming`. If the converter voltage is unknown, it is
    computed from the measured PCC voltage, assuming a constant converter current.

    If the bandwidth `alpha_o_dc` is given, the disturbance power of the DC bus is also
    estimated, which requires the capacitance `C_dc` in the parameters. The estimate is
    needed in the dual-voltage-forming mode.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters.
    alpha_o : float, optional
        Observer bandwidth (rad/s), defaults to 2*pi*50.
    alpha_o_dc : float | None, optional
        Bandwidth of the disturbance-power estimation (rad/s). Defaults to None, i.e.,
        the disturbance power is not estimated.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    def __init__(
        self,
        par: GridConverterPars,
        alpha_o: float = 2 * pi * 50,
        alpha_o_dc: float | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
        self.alpha_o: float = alpha_o
        self.alpha_o_dc: float | None = alpha_o_dc
        self.T_s: float = T_s
        self.power_observer: DisturbancePowerObserver | None = None
        if alpha_o_dc is not None:
            self.power_observer = DisturbancePowerObserver(par, alpha_o_dc, T_s)
        self._set_model(par.w_nom)
        # States: predicted grid voltage and converter current, and the angle
        self.u_g: complex = complex(par.u_nom)
        self.i_c: complex = 0j
        self.theta_c: float = 0.0

    def _set_model(self, w_g: float) -> None:
        """Set the hold-equivalent model at the angular frequency of the coordinates."""
        self.w_g: float = w_g
        # i_c(k+1) = Phi*i_c(k) + gamma_c*u_c(k) + gamma_g*u_g(k)
        self.Phi, Gamma = hold_equivalent(self.T_s, w_g)
        self.gamma_c = self.T_s * self.Phi / self.par.L
        self.gamma_g = -Gamma / self.par.L
        self.k_o = -expm1(-self.alpha_o * self.T_s) / self.gamma_g  # Observer gain

    def compute_output(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> DisturbanceObserverOutputs:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_c_ab : complex | None
            Converter voltage (V) in stationary coordinates, averaged over the ongoing
            sampling period, or None if unknown (e.g., with blocked gates).
        meas : Measurements
            Measured signals.

        Returns
        -------
        out : DisturbanceObserverOutputs
            Feedback signals for the control system.

        """
        # Transform the current into controller coordinates
        i_c = exp(-1j * self.theta_c) * meas.i_c_ab

        # Correct the predicted grid-voltage estimate
        u_g = self.u_g + self.k_o * (i_c - self.i_c)

        return self._get_outputs(u_c_ab, meas, i_c, u_g)

    def _get_outputs(
        self, u_c_ab: complex | None, meas: Measurements, i_c: complex, u_g: complex
    ) -> DisturbanceObserverOutputs:
        """Get the feedback signals corresponding to the corrected estimate."""
        # Converter voltage. If it is unknown, the voltage with which the current of the
        # model is constant in stationary coordinates is used.
        if u_c_ab is None:
            u_g_meas = exp(-1j * self.theta_c) * meas.u_g_ab
            u_c_zoh = -self.gamma_g / self.gamma_c * (u_g_meas + self.par.R * i_c)
        else:
            u_c_zoh = exp(-1j * self.theta_c) * u_c_ab

        s_g = 1.5 * u_g * i_c.conjugate()  # Complex power
        out = DisturbanceObserverOutputs(
            i_c=i_c,
            u_c_zoh=u_c_zoh,
            u_g=u_g,
            v_c=u_g + 1j * self.w_g * self.par.L * i_c,
            p_g=s_g.real,
            q_g=s_g.imag,
            w_c=self.w_g,
            theta_c=self.theta_c,
            u_dc=meas.u_dc,
        )
        if self.power_observer is not None:
            out.p_dis = self.power_observer.compute_output(out, u_c_ab is not None)
        return out

    def update(self, T_s: float, out: DisturbanceObserverOutputs) -> None:
        """Update the states."""
        # Predict the current, the grid voltage being constant in these coordinates
        self.i_c = (
            self.Phi * out.i_c
            + self.gamma_c * out.u_c_zoh
            + self.gamma_g * (out.u_g + self.par.R * out.i_c)
        )
        self.u_g = out.u_g
        self.theta_c = wrap(self.theta_c + T_s * self.w_g)
        if self.power_observer is not None:
            self.power_observer.update(T_s)


class DisturbancePowerObserver:
    """
    Observer of the disturbance power of the DC bus.

    The disturbance power is the external power fed to the DC bus minus the grid power
    and the resistive losses. The estimate is based on the energy balance of the DC-bus
    capacitor and the inductor, see :doc:`/control/grid/grid-forming`, and it is
    initially zero. `DisturbanceObserver` gives the signals of the grid side.

    """

    def __init__(self, par: GridConverterPars, alpha_o_dc: float, T_s: float) -> None:
        if par.C_dc is None:
            raise ValueError("The parameter C_dc is required")
        self.par = par
        self.C_dc = par.C_dc
        self.alpha_o_dc = alpha_o_dc
        self.T_s = T_s
        # Auxiliary power (state), None before the first sampling instant
        self.p_aux: float | None = None
        self._d_p_aux: float = 0.0  # Derivative of the state, saved for `update`

    def compute_output(
        self, out: DisturbanceObserverOutputs, voltage_known: bool
    ) -> float:
        """Compute the estimate from the signals of the grid side."""
        # Energy of the DC-bus capacitor and the inductor
        W = 0.5 * self.C_dc * out.u_dc**2 + 0.75 * self.par.L * abs(out.i_c) ** 2
        if self.p_aux is None:
            self.p_aux = -self.alpha_o_dc * W
        p_dis = self.p_aux + self.alpha_o_dc * W

        # The derivative of the grid power is obtained from the realized feedback
        # correction, including the current and voltage limitations. The realized
        # voltage is averaged over the ongoing sampling period in the controller
        # coordinates, i.e., rotated by half a sampling period. If the converter voltage
        # is unknown, the grid power is modeled as constant.
        if voltage_known:
            u_c = out.u_c_zoh * exp(-0.5j * out.w_c * self.T_s)
            e_c = u_c - out.v_c - self.par.R * out.i_c
            d_p_g = 1.5 / self.par.L * (out.u_g * e_c.conjugate()).real
        else:
            d_p_g = 0.0
        self._d_p_aux = -d_p_g - self.alpha_o_dc * p_dis
        return p_dis

    def update(self, T_s: float) -> None:
        """Update the state."""
        if self.p_aux is not None:
            self.p_aux += T_s * self._d_p_aux


# %%
class GridFormingControlLawBase:
    """
    Base class for the control laws of the grid-forming modes.

    The subclasses give the active-power reference in `compute_current_ref`. The control
    law, the current limitation, and the parameters are described in
    `GridFormingControlLaw`.

    """

    grid_forming = True

    def __init__(
        self, par: GridConverterPars, i_max: float, alpha_p: float, alpha_v: float
    ) -> None:
        self.par = par
        self.i_max = i_max
        self.alpha_p = alpha_p
        self.alpha_v = alpha_v

    def _get_power_error(
        self, ref: References, fbk: DisturbanceObserverOutputs
    ) -> float:
        """Get the error of the active power."""
        return ref.p_g - fbk.p_g

    def _compute_current_ref(
        self,
        p_g_ref: float,
        v_c_ref: float,
        fbk: DisturbanceObserverOutputs,
        k_c: float,
    ) -> References:
        """Compute the limited references from the active-power reference."""
        ref = References(v_c=v_c_ref)

        # Gains of the active power and the voltage magnitude
        k_p = self.alpha_p * self.par.L / (1.5 * ref.v_c)
        k_v = self.alpha_v / self.par.w_nom

        # Transform the current to the coordinates aligned with v_c
        exp_j_theta = exp(1j * phase(fbk.v_c))
        i_c = exp_j_theta.conjugate() * fbk.i_c

        # Transparent current limitation, the reactive-current correction first
        e_v = ref.v_c - abs(fbk.v_c)
        i_c = limit_current(i_c - 1j * k_v * e_v / k_c, self.i_max)

        # Limit the active-power reference to the rest of the current limit
        i_d_lim = sqrt(max(self.i_max**2 - i_c.imag**2, 0.0))
        p_max = 1.5 * abs(fbk.v_c) * i_d_lim
        ref.p_g = clip(p_g_ref, -p_max, p_max)

        # Active-current correction
        e_d = k_p * self._get_power_error(ref, fbk) + e_v
        i_d = clip(i_c.real + e_d / k_c, -i_d_lim, i_d_lim)
        ref.i_c = exp_j_theta * complex(i_d, i_c.imag)
        return ref

    def update(self, ref: References, fbk: DisturbanceObserverOutputs) -> None:
        """No states to update."""


class GridFormingControlLaw(GridFormingControlLawBase):
    """
    Control law for the grid-forming mode.

    The active power and the converter voltage magnitude are controlled [#Nur2024]_.
    This mode is of the reference-feedforward power-synchronization type, see
    `PowerSynchronizationController`. The feedback correction of the control law is
    converted to the current reference of the transparent current control. The
    correction of the reactive current is applied first, and the rest of the current
    limit `i_max` is available for the active current. The active-power reference is
    limited accordingly, similarly to [#Maa2026]_, which helps to maintain synchronism
    during grid-voltage sags.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters.
    i_max : float
        Maximum current (A), peak value.
    alpha_p : float, optional
        Power-control bandwidth (rad/s), defaults to 2*pi*50.
    alpha_v : float, optional
        Voltage-control bandwidth (rad/s), defaults to 2*pi*50.

    """

    dc_bus_forming = False

    def __init__(
        self,
        par: GridConverterPars,
        i_max: float,
        alpha_p: float = 2 * pi * 50,
        alpha_v: float = 2 * pi * 50,
    ) -> None:
        super().__init__(par, i_max, alpha_p, alpha_v)

    def compute_current_ref(
        self,
        p_g_ref: float,
        v_c_ref: float,
        fbk: DisturbanceObserverOutputs,
        k_c: float,
    ) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        p_g_ref : float
            Active-power reference (W).
        v_c_ref : float
            Converter voltage magnitude reference (V).
        fbk : DisturbanceObserverOutputs
            Feedback signals.
        k_c : float
            Current-control gain (Ω), which converts the feedback correction to the
            current reference.

        Returns
        -------
        References
            Reference signals with the limited converter current reference `i_c` in the
            controller coordinates and the limited active-power reference `p_g`.

        """
        return self._compute_current_ref(p_g_ref, v_c_ref, fbk, k_c)


class GridFollowingControlLaw:
    """
    Control law for the grid-following mode.

    The active and reactive powers are controlled [#Nur2024]_. The current corresponding
    to the power references is computed using the grid-voltage estimate, and its
    magnitude is limited. The feedback correction of the control law is converted to the
    current reference of the transparent current control.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters.
    i_max : float
        Maximum current (A), peak value.
    alpha_p : float, optional
        Power-control bandwidth (rad/s), defaults to 2*pi*50.

    """

    grid_forming = False
    dc_bus_forming = False

    def __init__(
        self, par: GridConverterPars, i_max: float, alpha_p: float = 2 * pi * 50
    ) -> None:
        self.par = par
        self.i_max = i_max
        self.alpha_p = alpha_p

    def compute_current_ref(
        self,
        p_g_ref: float,
        q_g_ref: float,
        fbk: DisturbanceObserverOutputs,
        k_c: float,
    ) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        p_g_ref : float
            Active-power reference (W).
        q_g_ref : float
            Reactive-power reference (VAr).
        fbk : DisturbanceObserverOutputs
            Feedback signals.
        k_c : float
            Current-control gain (Ω), which converts the feedback correction to the
            current reference.

        Returns
        -------
        References
            Reference signals with the limited converter current reference `i_c` in the
            controller coordinates and the limited power references `p_g` and `q_g`.

        """
        # Current corresponding to the power references
        ref = get_current_ref(p_g_ref, q_g_ref, fbk.u_g, self.i_max)

        # Transparent current limitation
        e_c = self.alpha_p * self.par.L * (ref.i_c - fbk.i_c)
        ref.i_c = limit_current(fbk.i_c + e_c / k_c, self.i_max)
        return ref

    def update(self, ref: References, fbk: DisturbanceObserverOutputs) -> None:
        """No states to update."""


# %%
class ObserverBasedGridController[Fbk: DisturbanceObserverOutputs]:
    """
    Disturbance-observer-based controller for grid converters.

    This implements the control method described in [#Nur2024]_. The control law
    determines the mode: grid-forming, grid-following, or dual-voltage-forming. The
    current reference given by the control law is realized with transparent current
    control, and the disturbance observer provides the integral action. The observer
    holds the states that the modes share, so the mode can be changed during the
    operation by replacing the attribute `control_law`. The dual-voltage-forming mode
    also needs the disturbance power of the DC bus from the observer. The type parameter
    is the type of the feedback signals.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters, the same as those of the parts.
    control_law : GridControlLaw[Fbk]
        Control law, e.g., :class:`GridFormingControlLaw`,
        :class:`GridFollowingControlLaw`, or :class:`DualVoltageFormingControlLaw`.
    observer : Observer[Fbk]
        Observer, e.g., :class:`DisturbanceObserver`.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*400.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    References
    ----------
    .. [#Nur2024] Nurminen, Mourouvin, Hinkkanen, Kukkola, "Multifunctional grid-forming
       converter control based on a disturbance observer," IEEE Trans. Power Electron.,
       2024, https://doi.org/10.1109/TPEL.2024.3433503

    .. [#Maa2026] Määttä, Hinkkanen, Nurminen, Karaca, Mourouvin, Kukkola, Harnefors,
       "Disturbance-observer-based grid-forming control for unbalanced grids," 2026,
       https://arxiv.org/abs/2608.11857

    """

    k_comp = 1.5

    def __init__(
        self,
        par: GridConverterPars,
        control_law: GridControlLaw[Fbk],
        observer: Observer[Fbk],
        alpha_c: float = 2 * pi * 400,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
        self.alpha_c = alpha_c
        self.T_s = T_s
        self.k_c = alpha_c * par.L  # Current-control gain
        self.control_law = control_law
        self.observer = observer
        check_sampling_period(T_s, observer)

    @property
    def control_law(self) -> GridControlLaw[Fbk]:
        """Control law, which can be replaced during the operation."""
        return self._control_law

    @control_law.setter
    def control_law(self, control_law: GridControlLaw[Fbk]) -> None:
        check_sampling_period(self.T_s, control_law)
        self._control_law = control_law

    @property
    def grid_forming(self) -> bool:
        """True if the mode takes the AC voltage reference."""
        return self.control_law.grid_forming

    @property
    def dc_bus_forming(self) -> bool:
        """True if the mode takes the DC-bus voltage reference."""
        return self.control_law.dc_bus_forming

    def get_feedback(self, u_c_ab: complex | None, meas: Measurements) -> Fbk:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(self, dc_ref: float, ac_ref: float, fbk: Fbk) -> References:
        """
        Compute references.

        The reference `dc_ref` is the active power or the DC-bus voltage, and `ac_ref`
        is the converter voltage magnitude or the reactive power, depending on the mode.

        """
        ref = self.control_law.compute_current_ref(dc_ref, ac_ref, fbk, self.k_c)
        ref.T_s = self.T_s
        ref.u_c = self._compute_voltage_ref(ref, fbk)
        return ref

    def _compute_voltage_ref(self, ref: References, fbk: Fbk) -> complex:
        """Compute the voltage reference of the transparent current control."""
        e_c = self.k_c * (ref.i_c - fbk.i_c)
        return fbk.v_c + self.par.R * fbk.i_c + e_c

    def compute_standby_output(self, fbk: Fbk) -> References:
        """Compute references while the gates are blocked."""
        # The references equal the feedback signals, so the voltage reference is the sum
        # of the estimated quasi-static converter voltage and the resistive voltage drop
        ref = References(T_s=self.T_s, p_g=fbk.p_g, i_c=fbk.i_c)
        if self.grid_forming:
            ref.v_c = abs(fbk.v_c)
        else:
            ref.q_g = fbk.q_g
        ref.u_c = self._compute_voltage_ref(ref, fbk)
        return ref

    def update(self, ref: References, fbk: Fbk) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.control_law.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        transform_to_v_c_coordinates(ts)


def transform_to_v_c_coordinates(ts: TimeSeries) -> None:
    """Transform the controller time series to the coordinates aligned with `v_c`."""
    rotate_coordinates(ts, np.angle(ts.fbk.v_c))
