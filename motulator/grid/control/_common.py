"""Common control functions and classes."""

from cmath import exp, phase
from collections.abc import Sequence
from dataclasses import dataclass
from math import copysign, inf, nan, pi, sqrt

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

    `ObserverBasedGridController` and its parts share these parameters. The object is
    immutable, since the parts compute their gains from the parameters when created.

    Parameters
    ----------
    L : float
        Total inductance estimate (H).
    R : float, optional
        Total series resistance estimate (Ω), defaults to 0.
    C_dc : float | None, optional
        DC-bus capacitance estimate (F), required by `DualDisturbanceObserver` and
        `DualVoltageFormingReferenceGenerator`.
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
class CurrentLimiter:
    """
    Limit the magnitude of the current, keeping its direction.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.

    """

    def __init__(self, i_max: float) -> None:
        self.i_max = i_max

    def __call__(self, i: complex) -> complex:
        """Limit the current (A) to `i_max`, keeping its direction."""
        if abs(i) > self.i_max:
            i = self.i_max * i / abs(i)
        return i


def get_current_ref(
    p_g_ref: float, q_g_ref: float, u_g: complex, current_limiter: CurrentLimiter
) -> References:
    """
    Get the limited current reference corresponding to the power references.

    The current is in the same coordinates as the voltage `u_g`. The power references
    corresponding to the limited current are also given. The DC-bus voltage controller
    uses the active power for its anti-windup.

    """
    # The voltage magnitude is bounded away from zero, and the direction is kept
    i_pq = (p_g_ref - 1j * q_g_ref) / (1.5 * max(abs(u_g), 1e-6))
    i_c = current_limiter(exp(1j * phase(u_g)) * i_pq)
    s_g = 1.5 * u_g * i_c.conjugate()
    return References(p_g=s_g.real, q_g=s_g.imag, i_c=i_c)


# %%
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

    def update(
        self, T_s: float, u_c: complex, i_c: complex, i_cn: complex = 0j
    ) -> None:
        """
        Update the maximum active power.

        In unbalanced conditions, the voltage reference `u_c` and the current `i_c` are
        the positive-sequence components, and `i_cn` is the negative-sequence current.

        """
        # Of the current left by the negative sequence, the reactive current q/abs(u_c)
        # is prioritized, and the rest gives the active-power limit
        i_max = max(self.i_d_max - abs(i_cn), 0.0)
        q = (u_c * i_c.conjugate()).imag
        p_max = 1.5 * sqrt(max((abs(u_c) * i_max) ** 2 - q**2, 0.0))
        self.p_max += T_s * self.alpha_l * (p_max - self.p_max)
