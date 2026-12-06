"""Current-vector control methods for induction machine drives."""

from collections.abc import Callable
from dataclasses import dataclass
from math import pi, sqrt

from scipy.optimize import root

from motulator.common.control import ComplexPIController, DiscreteComplexController
from motulator.common.control._base import TimeSeries
from motulator.common.utils._utils import clip
from motulator.drive.control._common import References
from motulator.drive.control._im_observers import (
    ObserverOutputs,
    StatorResistanceAdaptation,
    compute_feedback,
    create_speed_flux_observer,
    to_rotor_flux_coordinates,
)
from motulator.drive.utils._parameters import (
    BaseInductionMachineControlPars,
    InductionMachineInvGammaPars,
    inv_gamma_pars,
)


# %%
def _no_load_current(par: BaseInductionMachineControlPars, psi_s: float) -> float:
    """Stator current (A) at no load at the stator flux magnitude `psi_s` (Vs)."""

    # At no load, the rotor current is zero, and the stator current, the stator flux,
    # and the rotor flux are parallel
    def error(x: list[float]) -> list[float]:
        psi_s_x, i_r = par.hybrid_map(complex(x[0]), complex(x[1]))
        return [psi_s_x.real - psi_s, i_r.real]

    # Initial values from the hybrid map linearized at zero flux
    _, _, L_t, S, G_r = par.linearize_hybrid_map(0j, 0j)
    i_s = psi_s / (L_t[0, 0] + S[0, 0] ** 2 / G_r[0, 0])
    sol = root(error, [i_s, S[0, 0] * i_s / G_r[0, 0]], options={"xtol": 1e-12})
    if not (abs(sol.fun[0]) <= 1e-6 * psi_s and abs(sol.fun[1]) <= 1e-6 * sol.x[0]):
        raise ValueError(f"No-load current not solved at {psi_s} Vs: {sol.message}")
    return float(sol.x[0])


# %%
class CurrentReferenceGenerator:
    """
    Current reference generator.

    The d component `i_sd_ref` of the current reference sets the magnetization and the
    q component `i_sq_ref` the torque. The components are in the coordinates of the
    inverse-Γ rotor flux linkage ``psi_R = psi_s - L_sgm*i_s`` at the operating point,
    and the reference is returned in the coordinates of the feedback signals::

        i_s_ref = (i_sd_ref + 1j*i_sq_ref)*psi_R/abs(psi_R)

    If the component of `psi_R` along the rotor flux estimate `psi_r` is not positive,
    the reference is in the coordinates of `psi_r` and `i_sq_ref` is zero. This is the
    case at the start of the magnetization of a machine with deep rotor bars, whose
    `L_sgm` includes the inductance of the cage at low frequencies. At ``psi_r = 0``,
    the reference is not rotated. In the coordinates of `psi_R`, the torque is
    ``1.5*n_p*abs(psi_R)*i_sq``, where `i_sq` is the q component of the stator current,
    also with magnetic saturation. In the base-speed region, `i_sd_ref` is the stator
    current at no load at the nominal stator flux, solved from the hybrid map. In field
    weakening::

        i_sd_ref = (k_fw/s)*(u_s_max - abs(u_s_ref))

    where `1/s` refers to integration, ``u_s_max = k_u*u_dc/sqrt(3)`` is the maximum
    stator voltage in the linear modulation region, `u_s_ref` is the (unlimited) stator
    voltage reference, and `k_fw` is the field-weakening gain. The field-weakening
    method and its tuning correspond roughly to [#Hin2006]_. The q component is limited
    by the maximum stator current and the breakdown torque.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    psi_s_nom : float
        Nominal stator flux linkage (Vs).
    i_s_max : float
        Maximum stator current (A), at least the magnetizing current at `psi_s_nom`.
    w_s_nom : float
        Nominal stator angular frequency (rad/s).
    k_u : float
        Voltage utilization factor.
    k_fw : float | None
        Field-weakening gain (1/H). If None, ``2*R_R/(w_s_nom*L_sgm**2)`` is used, with
        the inverse-Γ model parameters at the operating point.

    References
    ----------
    .. [#Hin2006] Hinkkanen, Luomi, "Braking scheme for vector-controlled induction
       motor drives equipped with diode rectifier without braking resistor," IEEE Trans.
       Ind. Appl., 2006, https://doi.org/10.1109/TIA.2006.880852

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        psi_s_nom: float,
        i_s_max: float,
        w_s_nom: float,
        k_u: float,
        k_fw: float | None,
    ) -> None:
        self.i_s_max = i_s_max
        self.w_s_nom = w_s_nom
        self.k_u = k_u
        self.k_fw = k_fw
        self.i_sd_nom = _no_load_current(par, psi_s_nom)
        if i_s_max < self.i_sd_nom:
            raise ValueError(
                "i_s_max is less than the magnetizing current at psi_s_nom"
            )
        self.i_sd_ref = self.i_sd_nom  # Integral state
        self._k_fw = 0.0  # Field-weakening gain at the operating point

    def compute_output(
        self,
        tau_M_ref: float,
        fbk: ObserverOutputs,
        op_par: InductionMachineInvGammaPars,
    ) -> tuple[complex, float]:
        """
        Compute the stator current reference.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals.
        op_par : InductionMachineInvGammaPars
            Inverse-Γ model parameters at the operating point.

        Returns
        -------
        tuple[complex, float]
            Stator current reference (A) in the coordinates of the feedback signals and
            limited torque reference (Nm).

        """
        # Rotor flux of the inverse-Γ model and its direction
        psi_R_vec = fbk.psi_s - op_par.L_sgm * fbk.i_s
        psi_r = abs(fbk.psi_r)
        if (psi_R_vec * fbk.psi_r.conjugate()).real > 0:
            psi_R = abs(psi_R_vec)
            e_R = psi_R_vec / psi_R
        else:
            # The stator flux is still below the flux of the leakage inductance
            psi_R = 0.0
            e_R = fbk.psi_r / psi_r if psi_r > 0 else 1.0
        k_fw = 2 * op_par.R_R / (self.w_s_nom * op_par.L_sgm**2)
        self._k_fw = k_fw if self.k_fw is None else self.k_fw

        # Limits of the q component: the maximum current, with priority given to the d
        # component, and the breakdown torque
        i_sq_max_current = sqrt(self.i_s_max**2 - self.i_sd_ref**2)
        i_sq_max_breakdown = max(psi_R / op_par.L_sgm + self.i_sd_ref, 0.0)
        i_sq_max = min(i_sq_max_current, i_sq_max_breakdown)
        i_sq_ref = tau_M_ref / (1.5 * op_par.n_p * psi_R) if psi_R > 0 else 0
        i_sq_ref = clip(i_sq_ref, -i_sq_max, i_sq_max)
        i_s_ref = e_R * (self.i_sd_ref + 1j * i_sq_ref)

        # Limited torque (for the speed controller)
        tau_M_ref = 1.5 * op_par.n_p * psi_R * i_sq_ref

        return i_s_ref, tau_M_ref

    def update(self, T_s: float, u_s_ref: complex, u_dc: float) -> None:
        """
        Field-weakening based on the unlimited reference voltage.

        Parameters
        ----------
        T_s : float
            Sampling period (s).
        u_s_ref : complex
            Unlimited stator voltage reference (V).
        u_dc : float
            DC-bus voltage (V).

        """
        u_s_max = self.k_u * u_dc / sqrt(3)
        self.i_sd_ref += T_s * self._k_fw * (u_s_max - abs(u_s_ref))
        self.i_sd_ref = clip(self.i_sd_ref, -self.i_s_max, self.i_sd_nom)


# %%
@dataclass(kw_only=True)
class CurrentVectorControllerCfg:
    """
    Current-vector controller configuration.

    Parameters
    ----------
    psi_s_nom : float
        Nominal stator flux linkage (Vs).
    i_s_max : float
        Maximum stator current (A), at least the magnetizing current at `psi_s_nom`.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*200.
    alpha_i : float | None, optional
        Current-control integral-action bandwidth (rad/s), defaults to `alpha_c`. Not
        used if `discrete` is True.
    alpha_o : float | None, optional
        Speed estimation poles (rad/s). Defaults to 2*pi*60 if `sensorless` is True,
        otherwise 2*pi*400. If `J` is given, the default is halved, which keeps the
        speed estimation gain approximately the same.
    k_o : Callable[[float, float], complex] | None, optional
        Observer gain as a function of the electrical rotor angular speed and the
        inverse rotor time constant at the operating point. If None, defaults to
        ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)`` if
        `sensorless` is True, otherwise ``lambda w_m, alpha: 1 + 0.2*abs(w_m)/(alpha -
        1j*w_m)``.
    w_s_nom : float, optional
        Nominal stator angular frequency (rad/s), defaults to 2*pi*50.
    k_u : float, optional
        Voltage utilization factor, defaults to 0.95.
    k_fw : float | None, optional
        Field-weakening gain (1/H), defaults to `2*R_R/(w_s_nom*L_sgm**2)`.
    J : float | None, optional
        Inertia (kgm²). Defaults to None, meaning the mechanical system model is not
        used in speed estimation.
    R_s_adaptation : StatorResistanceAdaptation | None, optional
        Stator resistance adaptation in sensorless control. Defaults to None, i.e., the
        stator resistance estimate is `par.R_s`.
    sensorless : bool, optional
        If True, sensorless control is used, defaults to True.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.
    discrete : bool, optional
        If True, the direct discrete-time current controller is used instead of the
        continuous-time design, defaults to False.

    """

    psi_s_nom: float
    i_s_max: float
    alpha_c: float = 2 * pi * 200
    alpha_i: float | None = None
    alpha_o: float | None = None
    k_o: Callable[[float, float], complex] | None = None
    w_s_nom: float = 2 * pi * 50
    k_u: float = 0.95
    k_fw: float | None = None
    J: float | None = None
    R_s_adaptation: StatorResistanceAdaptation | None = None
    sensorless: bool = True
    T_s: float = 125e-6
    discrete: bool = False


class CurrentVectorController:
    """
    Current-vector controller for induction machine drives.

    The reference and measured currents are mapped by the hybrid map of the machine to
    the stator flux linkages at the rotor flux estimate, relative to the stator flux
    linkage at zero current, i.e., to the leakage flux linkages ``L_sgm*i_s`` of the
    inverse-Γ model. These flux linkages are controlled by the 2DOF PI controller or, if
    `discrete` is True, by the direct discrete-time controller. The magnetic saturation
    is thus taken into account as in the flux-linkage-based current control of
    synchronous machines [#Awa2019a]_.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    cfg : CurrentVectorControllerCfg
        Current-vector controller configuration.

    References
    ----------
    .. [#Awa2019a] Awan, Saarakkala, Hinkkanen, "Flux-linkage-based current control of
       saturated synchronous motors," IEEE Trans. Ind. Appl., 2019,
       https://doi.org/10.1109/TIA.2019.2919258

    """

    def __init__(
        self, par: BaseInductionMachineControlPars, cfg: CurrentVectorControllerCfg
    ) -> None:
        self.par = par
        self.cfg = cfg
        self.sensorless = cfg.sensorless
        self._cage = par.cage  # Read once, since the property builds the impedance
        self.reference_gen = CurrentReferenceGenerator(
            par, cfg.psi_s_nom, cfg.i_s_max, cfg.w_s_nom, cfg.k_u, cfg.k_fw
        )
        # Controllers of the leakage flux linkages
        self.current_ctrl: ComplexPIController | DiscreteComplexController
        if cfg.discrete:
            self.current_ctrl = DiscreteComplexController(cfg.alpha_c, cfg.T_s)
        else:
            alpha_i = cfg.alpha_c if cfg.alpha_i is None else cfg.alpha_i
            self.current_ctrl = ComplexPIController(
                k_p=cfg.alpha_c + alpha_i, k_i=cfg.alpha_c * alpha_i, k_t=cfg.alpha_c
            )
        self.observer = create_speed_flux_observer(
            par,
            cfg.alpha_o,
            cfg.T_s,
            cfg.k_o,
            cfg.sensorless,
            cfg.J,
            cfg.R_s_adaptation,
        )
        # The discrete-time current controller compensates for the delays itself
        self.k_comp = 0.0 if cfg.discrete else 1.5
        self.T_s = cfg.T_s

    def get_feedback(
        self,
        u_s_ab: complex | None,
        i_s_ab: complex,
        w_M_meas: float | None,
        theta_M_meas: float | None,
    ) -> ObserverOutputs:
        """Get the feedback signals."""
        return compute_feedback(
            self.observer, self.sensorless, u_s_ab, i_s_ab, w_M_meas
        )

    def compute_output(self, tau_M_ref: float, fbk: ObserverOutputs) -> References:
        """Compute references."""
        ref = References(T_s=self.T_s, tau_M=tau_M_ref)
        # Machine model at the operating point of the estimates
        lin = self.par.linearize_hybrid_map(fbk.i_s, fbk.psi_r)
        op_par = inv_gamma_pars(self.par, self._cage, fbk.psi_r, lin)
        ref.i_s, ref.tau_M = self.reference_gen.compute_output(ref.tau_M, fbk, op_par)
        # Map the currents to the stator flux linkages relative to zero current
        psi_ref, psi_0 = (
            self.par.hybrid_map(i_s, fbk.psi_r)[0] for i_s in (ref.i_s, 0j)
        )
        ref.u_s = self.current_ctrl.compute_output(psi_ref - psi_0, lin.psi_s - psi_0)
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref.T_s, ref.u_s, fbk.u_dc)
        # The discrete-time controller takes its limited output, except with blocked
        # gates, when the open-circuit voltage of the observer is the realized one
        u_s = ref.u_s_lim if self.cfg.discrete and ref.enabled else fbk.u_s
        self.current_ctrl.update(ref.T_s, u_s, fbk.w_c)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        to_rotor_flux_coordinates(ts)
