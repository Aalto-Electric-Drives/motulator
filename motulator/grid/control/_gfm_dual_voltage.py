"""Dual-voltage-forming mode of disturbance-observer-based control."""

from cmath import exp
from dataclasses import dataclass
from math import pi

from motulator.grid.control._base import Measurements
from motulator.grid.control._common import GridConverterPars, References
from motulator.grid.control._gfm_observer import (
    DisturbanceObserver,
    DisturbanceObserverOutputs,
    GridFormingReferenceGeneratorBase,
)


# %%
@dataclass(kw_only=True)
class DualDisturbanceObserverOutputs(DisturbanceObserverOutputs):
    """Feedback signals, including the disturbance power."""

    p_dis: float  # Disturbance power


class DualDisturbanceObserver(DisturbanceObserver):
    """
    Disturbance observer of the grid voltage and the DC-bus power.

    This observer extends `DisturbanceObserver` with an estimate of the disturbance
    power, i.e., the external power fed to the DC bus minus the grid power and the
    resistive losses. The estimate is based on the energy balance of the DC-bus
    capacitor and the inductor [#Mou2025]_, and it is initially zero. If the converter
    voltage is unknown, the grid power is modeled as constant. This observer can be used
    in all the modes of `ObserverBasedGridController`.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters, including the capacitance `C_dc`.
    alpha_o : float, optional
        Observer bandwidth of the grid voltage (rad/s), defaults to 2*pi*100.
    alpha_o_dc : float, optional
        Observer bandwidth of the disturbance power (rad/s), defaults to 2*pi*60.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    def __init__(
        self,
        par: GridConverterPars,
        alpha_o: float = 2 * pi * 100,
        alpha_o_dc: float = 2 * pi * 60,
        T_s: float = 125e-6,
    ) -> None:
        super().__init__(par, alpha_o, T_s=T_s)
        if par.C_dc is None:
            raise ValueError("The parameter C_dc is required")
        self.C_dc = par.C_dc
        self.alpha_o_dc = alpha_o_dc
        # Auxiliary power (state), None before the first sampling instant
        self.p_aux: float | None = None
        self._d_p_aux: float = 0.0  # Derivative of the state, saved for `update`

    def compute_output(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> DualDisturbanceObserverOutputs:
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
        out : DualDisturbanceObserverOutputs
            Feedback signals for the control system.

        """
        out = super().compute_output(u_c_ab, meas)
        p_dis = self._get_disturbance_power(u_c_ab, meas, out)
        return DualDisturbanceObserverOutputs(**vars(out), p_dis=p_dis)

    def _get_disturbance_power(
        self,
        u_c_ab: complex | None,
        meas: Measurements,
        out: DisturbanceObserverOutputs,
    ) -> float:
        """Get the estimate and compute the derivative of the auxiliary power."""
        # Energy of the DC-bus capacitor and the inductor
        W = 0.5 * self.C_dc * meas.u_dc**2 + 0.75 * self.par.L * abs(out.i_c) ** 2
        if self.p_aux is None:
            self.p_aux = -self.alpha_o_dc * W
        p_dis = self.p_aux + self.alpha_o_dc * W

        # The derivative of the grid power is obtained from the realized feedback
        # correction, including the current and voltage limitations. The realized
        # voltage is averaged over the ongoing sampling period in the observer
        # coordinates, i.e., rotated by half a sampling period.
        if u_c_ab is None:
            d_p_g = 0.0
        else:
            u_c = out.u_c_zoh * exp(-0.5j * out.w_c * self.T_s)
            e_c = u_c - out.v_c - self.par.R * out.i_c
            d_p_g = 1.5 / self.par.L * (out.u_g * e_c.conjugate()).real
        self._d_p_aux = -d_p_g - self.alpha_o_dc * p_dis
        return p_dis

    def update(self, T_s: float, out: DisturbanceObserverOutputs) -> None:
        """Update the states."""
        super().update(T_s, out)
        if self.p_aux is not None:
            self.p_aux += T_s * self._d_p_aux


# %%
class DualVoltageFormingReferenceGenerator(GridFormingReferenceGeneratorBase):
    """
    Current reference generator for the dual-voltage-forming mode.

    The DC-bus voltage and the converter voltage magnitude are controlled [#Mou2025]_.
    The control law and the current limitation are those of the grid-forming mode, see
    `GridFormingReferenceGenerator`. The active-power reference is the estimated
    external power fed to the DC bus, excluding the losses, corrected in proportion to
    the error of the DC-bus energy. The external power is obtained from the disturbance
    power given by `DualDisturbanceObserver`, so no cascaded DC-bus voltage controller
    is needed.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters, including the capacitance `C_dc`.
    i_max : float
        Maximum current (A), peak value.
    R_a : float | None, optional
        Active resistance (Ω), defaults to `u_nom/i_max`.
    k_v : float, optional
        Voltage control gain, defaults to 2. The value `alpha_o/w_nom` can be used,
        where `alpha_o` is the observer bandwidth.
    alpha_dc : float, optional
        Approximate closed-loop bandwidth of the DC-bus energy control (rad/s), defaults
        to 2*pi*7.5.

    References
    ----------
    .. [#Mou2025] Mourouvin, Nurminen, Hinkkanen, Routimo, "Direct DC-bus control for
       grid-forming converters: Toward the concept of dual-voltage-forming converters,"
       IEEE Trans. Power Electron., 2025, https://doi.org/10.1109/TPEL.2025.3537332

    """

    dc_bus_forming = True

    def __init__(
        self,
        par: GridConverterPars,
        i_max: float,
        R_a: float | None = None,
        k_v: float = 2.0,
        alpha_dc: float = 2 * pi * 7.5,
    ) -> None:
        if R_a is None:
            R_a = par.u_nom / i_max
        super().__init__(par, i_max, R_a, k_v)
        if par.C_dc is None:
            raise ValueError("The parameter C_dc is required")
        self.C_dc = par.C_dc
        self.alpha_dc = alpha_dc

    def compute_current_ref(
        self,
        u_dc_ref: float,
        v_c_ref: float,
        fbk: DualDisturbanceObserverOutputs,
        k_c: float,
    ) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        u_dc_ref : float
            DC-bus voltage reference (V).
        v_c_ref : float
            Converter voltage magnitude reference (V).
        fbk : DualDisturbanceObserverOutputs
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
        # Error of the DC-bus energy
        e_W = 0.5 * self.C_dc * (u_dc_ref**2 - fbk.u_dc**2)
        p_g_ref = fbk.p_dis + fbk.p_g - self.alpha_dc * e_W
        return self._compute_current_ref(p_g_ref, v_c_ref, fbk, k_c)
