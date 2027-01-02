"""Dual-voltage-forming mode of disturbance-observer-based control."""

from math import isnan, pi

from motulator.grid.control._common import GridConverterPars, References
from motulator.grid.control._gfm_observer import (
    DisturbanceObserverOutputs,
    GridFormingControlLawBase,
)


# %%
class DualVoltageFormingControlLaw(GridFormingControlLawBase):
    """
    Control law for the dual-voltage-forming mode.

    The DC-bus voltage and the converter voltage magnitude are controlled [#Mou2025]_.
    The control law and the current limitation are those of the grid-forming mode, see
    `GridFormingControlLaw`. The active-power reference is the estimated external power
    fed to the DC bus, excluding the losses, corrected in proportion to the error of the
    DC-bus energy. The external power is obtained from the disturbance power given by
    the observer, so no cascaded DC-bus voltage controller is needed.

    The bandwidth `alpha_o_dc` of `DisturbanceObserver` must be given. With the default
    bandwidths of this control law, `alpha_o` = 2*pi*100 and `alpha_o_dc` = 2*pi*60 can
    be used.

    Parameters
    ----------
    par : GridConverterPars
        Grid converter parameters, including the capacitance `C_dc`.
    i_max : float
        Maximum current (A), peak value.
    alpha_p : float, optional
        Power-control bandwidth (rad/s), defaults to 2*pi*150.
    alpha_v : float, optional
        Voltage-control bandwidth (rad/s), defaults to 2*pi*100.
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
        alpha_p: float = 2 * pi * 150,
        alpha_v: float = 2 * pi * 100,
        alpha_dc: float = 2 * pi * 7.5,
    ) -> None:
        super().__init__(par, i_max, alpha_p, alpha_v)
        if par.C_dc is None:
            raise ValueError("The parameter C_dc is required")
        self.C_dc = par.C_dc
        self.alpha_dc = alpha_dc

    def compute_current_ref(
        self,
        u_dc_ref: float,
        v_c_ref: float,
        fbk: DisturbanceObserverOutputs,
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
        if isnan(fbk.p_dis):
            raise ValueError("The observer needs alpha_o_dc in this mode")
        # Error of the DC-bus energy
        e_W = 0.5 * self.C_dc * (u_dc_ref**2 - fbk.u_dc**2)
        p_g_ref = fbk.p_dis + fbk.p_g - self.alpha_dc * e_W
        return self._compute_current_ref(p_g_ref, v_c_ref, fbk, k_c)
