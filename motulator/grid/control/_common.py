"""Common control functions and classes."""

from cmath import exp, phase
from collections.abc import Sequence
from dataclasses import dataclass
from math import inf, nan, pi, sqrt

from motulator.common.control._controllers import PIController


# %%
@dataclass
class References:
    """Reference signals of the grid converter controllers, NaN if not used."""

    T_s: float = nan  # Sampling period for the next control step
    p_g: float = nan  # Active-power reference
    q_g: float = nan  # Reactive-power reference
    v_c: float = nan  # Converter voltage magnitude reference
    u_c: complex = complex(nan, nan)  # Converter voltage reference
    i_c: complex = complex(nan, nan)  # Converter current reference
    u_dc: float = nan  # DC-bus voltage reference (set by the control system)
    d_abc: Sequence[float] = (nan, nan, nan)  # Duty ratios (set by the control system)
    enabled: bool = True  # Gate enable (set by the control system)


# %%
@dataclass(frozen=True, kw_only=True)
class GridConverterPars:
    """
    Grid converter parameters for the control system.

    The disturbance-observer-based controllers and their parts share these parameters.
    The object is immutable, since the parts compute their gains from the parameters
    when created.

    Parameters
    ----------
    L : float
        Total inductance estimate (H).
    R : float, optional
        Total series resistance estimate (Ω), defaults to 0.
    C_dc : float | None, optional
        DC-bus capacitance estimate (F), required by `DualDisturbanceObserver` and
        `DualVoltageFormingControlLaw`.
    u_nom : float, optional
        Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
    w_nom : float, optional
        Nominal grid angular frequency (rad/s), defaults to 2*pi*50.

    """

    L: float
    R: float = 0.0
    C_dc: float | None = None
    u_nom: float = sqrt(2 / 3) * 400
    w_nom: float = 2 * pi * 50


# %%
class DCBusVoltageController(PIController):
    """
    DC-bus voltage PI controller.

    This controller regulates the energy stored in the DC-bus capacitor (scaled square
    of the DC-bus voltage) in order to have a linear closed-loop system [#Hur2001]_.

    Parameters
    ----------
    C_dc : float
        DC-bus capacitance estimate (F).
    alpha_dc : float
        Magnitude of the double closed-loop pole (rad/s). The reference-tracking
        bandwidth is about `2.5*alpha_dc`.
    p_max : float, optional
        Limit for the maximum converter power (W), defaults to `inf`.

    References
    ----------
    .. [#Hur2001] Hur, Jung, Nam, "A fast dynamic DC-link power-balancing scheme for a
       PWM converter-inverter system," IEEE Trans. Ind. Electron., 2001,
       https://doi.org/10.1109/41.937412

    """

    def __init__(self, C_dc: float, alpha_dc: float, p_max: float = inf) -> None:
        super().__init__(k_p=-2 * alpha_dc, k_i=-(alpha_dc**2), u_max=p_max)
        self.C_dc = C_dc

    def compute_output(self, y_ref: float, y: float, u_ff: float = 0.0) -> float:
        """
        Compute the active-power reference.

        Parameters
        ----------
        y_ref : float
            DC-bus voltage reference (V).
        y : float
            DC-bus voltage (V).
        u_ff : float, optional
            Feedforward power (W), defaults to 0.

        Returns
        -------
        float
            Active-power reference (W).

        """
        W_dc_ref = 0.5 * self.C_dc * y_ref**2  # y_ref = u_dc_ref
        W_dc = 0.5 * self.C_dc * y**2  # y = u_dc
        return super().compute_output(W_dc_ref, W_dc, u_ff)


# %%
def limit_current(i: complex, i_max: float) -> complex:
    """Limit the magnitude of the current (A), keeping its direction."""
    return i_max * i / abs(i) if abs(i) > i_max else i


def get_current_ref(
    p_g_ref: float, q_g_ref: float, u_g: complex, i_max: float
) -> References:
    """
    Get the limited current reference corresponding to the power references.

    The current is in the same coordinates as the voltage `u_g`, and its maximum
    magnitude is `i_max`. The power references corresponding to the limited current are
    also given. The DC-bus voltage controller uses the active power for its anti-windup.

    """
    # The voltage magnitude is bounded away from zero, and the direction is kept
    i_pq = (p_g_ref - 1j * q_g_ref) / (1.5 * max(abs(u_g), 1e-6))
    i_c = limit_current(exp(1j * phase(u_g)) * i_pq, i_max)
    s_g = 1.5 * u_g * i_c.conjugate()
    return References(p_g=s_g.real, q_g=s_g.imag, i_c=i_c)
