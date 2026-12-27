"""Sensorless control with signal injection for synchronous machine drives."""

from cmath import exp
from collections import deque

from motulator.common.utils._utils import wrap
from motulator.drive.control._base import Measurements
from motulator.drive.control._common import SpeedObserver, matched_pole
from motulator.drive.control._sm_observers import ObserverOutputs, default_alpha_o
from motulator.drive.utils._parameters import BaseSynchronousMachineControlPars


# %%
class SquareWaveInjection:
    """Square-wave injection in the estimated d axis and demodulation of the position
    error signal, with the computational delay taken into account."""

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        U_inj: float,
        N_inj: int,
        T_s: float,
    ) -> None:
        if N_inj < 1:
            raise ValueError("N_inj must be a positive integer")
        self.par = par
        self.U_inj = U_inj
        self.N_inj = N_inj
        # Constant error gain based on the unsaturated inductances
        L_s = par.incr_ind_mat(0j)
        self.k = 0.5 * L_s[0, 0] / (L_s[1, 1] - L_s[0, 0]) / par.n_p
        self.u_sd_inj: float = U_inj
        self._T_s = T_s
        self._psi_sq_history: deque[float] = deque(maxlen=2 * N_inj + 1)
        # Injected voltages over the previous and the ongoing sampling periods
        self._u_sd_inj_history: deque[float] = deque([0.0, 0.0], maxlen=2)
        self._eps: float = 0.0
        self._inj_counter: int = 0

    def compute_error(self, i_s_ab: complex, theta_m: float) -> float:
        """Compute mechanical position error signal."""
        if self._u_sd_inj_history[-1] == 0:  # No injection over the ongoing period
            self._psi_sq_history.clear()
            self._eps = 0.0
            return self._eps

        # Apply the flux map to compensate the cross saturation
        i_s = exp(-1j * theta_m) * i_s_ab
        psi_sq = complex(self.par.psi_s_dq(i_s)).imag
        self._psi_sq_history.append(psi_sq)

        if len(self._psi_sq_history) < 2 * self.N_inj + 1:
            return self._eps
        # Due to the computational delay of one sampling period, the applied injection
        # voltage changes its sign one sampling period after the counter wraps around
        if self._inj_counter != 1 % self.N_inj:
            return self._eps

        # Compute the second difference over two injection half-periods
        d_psi_sq = (
            self._psi_sq_history[-1]
            - 2.0 * self._psi_sq_history[-1 - self.N_inj]
            + self._psi_sq_history[-1 - 2 * self.N_inj]
        )

        # Update the error signal at the transitions of the applied injection voltage,
        # using the voltage applied over the previous sampling period
        u_sd_inj = self._u_sd_inj_history[0]
        self._eps = self.k * d_psi_sq / (u_sd_inj * self.N_inj * self._T_s)
        return self._eps

    def update(self, T_s: float, u_sd_inj: float) -> None:
        """Update the states after injecting the voltage `u_sd_inj`."""
        self._u_sd_inj_history.append(u_sd_inj)
        self._inj_counter = (self._inj_counter + 1) % self.N_inj
        if self._inj_counter == 0:
            self.u_sd_inj = -self.u_sd_inj
        self._T_s = T_s


# %%
class SignalInjectionObserver:
    """
    Speed and angle observer with signal injection.

    This class implements a square-wave signal injection for low-speed operation
    [#Yoo2011]_, with the demodulation according to [#Kim2012]_. Cross-saturation errors
    are compensated for using flux maps [#Cap2001]_. A related adjustable-frequency
    method is presented in [#Yu2022]_. The speed is estimated by a phase-locked loop or,
    if the inertia `J` is given, by the speed observer based on the mechanical model
    [#Kim2003]_. While the voltage is unknown, no voltage is injected, and the angle
    estimate follows the speed estimate.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    U_inj : float, optional
        Injected voltage amplitude (V), defaults to 250.
    N_inj : int, optional
        Number of sampling periods per injection voltage half-period, defaults to 1. The
        injection frequency is ``1/(2*N_inj*T_s)``. Reducing this frequency requires
        reducing `alpha_o` accordingly.
    alpha_o : float | None, optional
        Speed estimation poles (rad/s). Defaults to 2*pi*50, divided by sqrt(3) if `J`
        is given.
    J : float | None, optional
        Inertia of the mechanical system (kgm²). Defaults to None, which means the
        mechanical system model is not used.
    T_s : float, optional
        Sampling period (s) of the controller, used in the gain selection, defaults to
        125e-6.

    References
    ----------
    .. [#Yoo2011] Yoon, Sul, Morimoto, Ide, "High-bandwidth sensorless algorithm for AC
       machines based on square-wave-type voltage injection," IEEE Trans. Ind. Appl.,
       2011, https://doi.org/10.1109/TIA.2011.2126552

    .. [#Kim2012] Kim, Ha, Sul, "PWM switching frequency signal injection sensorless
       method in IPMSM," IEEE Trans. Ind. Appl., 2012,
       https://doi.org/10.1109/TIA.2012.2210175

    .. [#Cap2001] Capecchi, Guglielmi, Pastorelli, Vagati, "Position-sensorless control
       of the transverse-laminated synchronous reluctance motor," IEEE Trans. Ind.
       Appl., 2001, https://doi.org/10.1109/28.968190

    .. [#Yu2022] Yu, Wang, "Position sensorless control of IPMSM using adjustable
       frequency setting square-wave voltage injection," IEEE Trans. Power Electron.,
       2022, https://doi.org/10.1109/TPEL.2022.3179611

    .. [#Kim2003] Kim, Harke, Lorenz, "Sensorless control of interior permanent-magnet
       machine drives with zero-phase lag position estimation," IEEE Trans. Ind. Appl.,
       2003, https://doi.org/10.1109/TIA.2003.818966

    """

    sensorless = True

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        U_inj: float = 250,
        N_inj: int = 1,
        alpha_o: float | None = None,
        J: float | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
        self.U_inj = U_inj
        self.N_inj = N_inj
        self.alpha_o = default_alpha_o(True, J) if alpha_o is None else alpha_o
        self.J = J
        self.T_s = T_s

        # Configure observer gains for critically damped dynamics, with the poles
        # matched to the sampling period
        alpha_o = matched_pole(self.alpha_o, T_s)
        if J is None:
            self.k_theta = 2 * alpha_o
            k_w = alpha_o**2
            k_tau = 0.0
        else:
            self.k_theta = 3 * alpha_o
            k_w = 3 * alpha_o**2
            k_tau = J * alpha_o**3

        self.speed_observer = SpeedObserver(k_w, k_tau, J)
        self.injection = SquareWaveInjection(par, U_inj, N_inj, T_s)
        self.theta_m: float = 0.0  # State

    @property
    def w_M(self) -> float:
        """Mechanical angular rotor speed estimate (rad/s), also an initial value."""
        return self.speed_observer.w_M

    @w_M.setter
    def w_M(self, value: float) -> None:
        self.speed_observer.w_M = value

    def compute_output(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> ObserverOutputs:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_c_ab : complex | None
            Converter voltage (V) in stationary coordinates, or None if unknown.
        meas : Measurements
            Measured signals.

        Returns
        -------
        out : ObserverOutputs
            Feedback signals for the control system.

        """
        par, i_s_ab = self.par, meas.i_c_ab
        w_M, tau_L = self.speed_observer.compute_output()
        w_m = par.n_p * w_M

        # Current vector in (estimated) rotor coordinates and the flux map
        i_s = exp(-1j * self.theta_m) * i_s_ab
        psi_s = complex(par.psi_s_dq(i_s))

        # Voltage vector, mechanical position error signal, and injected voltage
        if u_c_ab is not None:
            u_s_zoh = exp(-1j * self.theta_m) * u_c_ab
            eps = self.injection.compute_error(i_s_ab, self.theta_m)
            u_sd_inj = self.injection.u_sd_inj
        else:  # Open-circuit voltage and no injection if the voltage is unknown
            u_s_zoh = 1j * w_m * psi_s + par.R_s * i_s
            eps, u_sd_inj = 0.0, 0.0

        return ObserverOutputs(
            i_s=i_s,
            u_s_zoh=u_s_zoh,
            psi_s=psi_s,
            # Torque estimate based on the measured current and the flux map
            tau_M=1.5 * par.n_p * (i_s * psi_s.conjugate()).imag,
            w_c=w_m + self.k_theta * par.n_p * eps,
            w_m=w_m,
            w_M=w_M,
            theta_c=self.theta_m,
            theta_m=self.theta_m,
            psi_f=par.psi_f,
            tau_L=tau_L,
            eps=eps,
            u_sd_inj=u_sd_inj,
        )

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update the states."""
        self.speed_observer.update(T_s, out.eps, out.tau_M)
        self.theta_m = wrap(self.theta_m + T_s * out.w_c)
        self.injection.update(T_s, out.u_sd_inj)
