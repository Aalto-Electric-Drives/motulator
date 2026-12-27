"""Feedforward reference generation methods for synchronous machine drives."""

from cmath import exp, phase
from functools import partial
from itertools import chain
from math import inf, pi, sqrt

import numpy as np
from scipy.optimize import root_scalar

from motulator.common.utils._utils import clip, wrap
from motulator.drive.control._common import References
from motulator.drive.control._sm_observers import ObserverOutputs
from motulator.drive.utils._parameters import (
    BaseSynchronousMachineControlPars,
    aux_current,
    aux_flux,
    mat_vec,
)
from motulator.drive.utils._sm_control_loci import ControlLoci

EPS = 1e-4


# %%
class ReferenceGeneratorBase:
    """
    Base class for the optimal reference generators of synchronous machines.

    The subclasses give the MTPA flux in `_get_mtpa_flux` and the maximum torque of the
    current and MTPV limits in `_get_max_torque`. The current reference, needed only for
    current-vector control, is a state driven toward the flux and torque references by a
    tracking law [#Sar2026]_. The parameters are described in `ReferenceGenerator`.

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        i_s_max: float,
        psi_s_min: float | None,
        psi_s_max: float,
        k_u: float,
        k_mtpv: float,
        alpha_ref: float,
    ) -> None:
        self.par = par
        self.i_s_max = i_s_max
        self.k_u = k_u
        self.k_mtpv = k_mtpv
        self.alpha_ref = alpha_ref

        self.psi_s_min = par.psi_f if psi_s_min is None else psi_s_min
        self.psi_s_max = psi_s_max
        if par.psi_f == 0 and self.psi_s_min <= 0:
            raise ValueError("psi_s_min must be positive for machines without PMs.")

        self.i_s_ref = 0j  # Current-reference state, initialized by the subclasses
        self._i_s_err: complex = 0j  # Tracking error of the state, for `update`

    def _evaluate(self, i_s: complex) -> tuple[complex, float]:
        """Flux linkage and torque produced by the given current."""
        psi_s = complex(self.par.psi_s_dq(i_s))
        tau_M = 1.5 * self.par.n_p * (i_s * psi_s.conjugate()).imag
        return psi_s, tau_M

    def _get_mtpa_flux(self, tau_M_abs: float) -> float:
        """MTPA flux magnitude at the given torque magnitude."""
        raise NotImplementedError

    def _get_max_torque(self, psi_s_abs: float) -> float:
        """Maximum torque (current and MTPV limits) at the given flux magnitude."""
        raise NotImplementedError

    def compute_flux_and_torque_refs(
        self, tau_M_ref: float, fbk: ObserverOutputs
    ) -> References:
        """
        Compute the flux and torque references.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals, of which `w_m` and `u_dc` are used.

        Returns
        -------
        References
            Reference signals with the stator flux magnitude reference `psi_s` and the
            limited torque reference `tau_M`.

        """
        # MTPA flux, limited by the available voltage (field weakening)
        psi_s_ref = clip(
            self._get_mtpa_flux(abs(tau_M_ref)), self.psi_s_min, self.psi_s_max
        )
        if fbk.w_m != 0:
            u_s_max = self.k_u * fbk.u_dc / sqrt(3)
            psi_s_ref = min(psi_s_ref, u_s_max / abs(fbk.w_m))
        # Current and MTPV limits
        tau_M_max = self._get_max_torque(psi_s_ref)
        return References(tau_M=clip(tau_M_ref, -tau_M_max, tau_M_max), psi_s=psi_s_ref)

    def compute_current_ref(self, tau_M_ref: float, fbk: ObserverOutputs) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals, of which `w_m`, `u_dc`, and `caught` are used.

        Returns
        -------
        References
            Reference signals with the current reference `i_s` in rotor coordinates in
            addition to the flux and torque references.

        """
        ref = self.compute_flux_and_torque_refs(tau_M_ref, fbk)
        if fbk.caught:  # Restart from zero current after a flying start
            self.i_s_ref = 0j
        # The state corresponds to the torque magnitude
        ref.i_s = self.i_s_ref if ref.tau_M >= 0 else self.i_s_ref.conjugate()
        self._i_s_err = self._get_current_error(ref)
        return ref

    def _get_current_error(self, ref: References) -> complex:
        """Tracking error of the current-reference state."""
        psi_s, tau_M = self._evaluate(self.i_s_ref)
        psi_s_abs = abs(psi_s)
        if psi_s_abs == 0:
            return 0j
        L_s = self.par.incr_ind_mat(self.i_s_ref)
        psi_a = aux_flux(self.i_s_ref, psi_s, L_s)
        ell = mat_vec(L_s, psi_s) / psi_s_abs
        den = (psi_a * ell.conjugate()).real
        if den == 0:
            return 0j
        err_tau = (abs(ref.tau_M) - tau_M) / (1.5 * self.par.n_p)
        err_psi = ref.psi_s - psi_s_abs
        return (1j * ell * err_tau + psi_a * err_psi) / den

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update the current-reference state."""
        self.i_s_ref += ref.T_s * self.alpha_ref * self._i_s_err


# %%
class ReferenceGenerator(ReferenceGeneratorBase):
    """
    Optimal feedforward reference generator for synchronous machines.

    This class computes the optimal flux, limited torque, and current references from a
    given torque reference. The MTPA locus as well as the current, voltage, and MTPV
    limits are taken into account. This class can be used also for a saturated machine
    model. The flux and torque references are computed using precomputed lookup tables
    [#Mey2006]_, [#Awa2018]_. The current reference is generated dynamically using a
    tracking law [#Sar2026]_.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    i_s_max : float
        Maximum stator current (A).
    psi_s_min : float, optional
        Minimum stator flux (Vs), defaults to `par.psi_f`. It must be given for machines
        without PMs.
    psi_s_max : float, optional
        Maximum stator flux (Vs), defaults to `inf`.
    k_u : float, optional
        Voltage utilization factor, defaults to 0.9.
    k_mtpv : float, optional
        MTPV margin, defaults to 0.9.
    alpha_ref : float, optional
        Bandwidth of the current-reference tracking (rad/s) in current-vector control,
        defaults to 2*pi*100. It should be well below the sampling frequency to maintain
        a numerical margin.

    References
    ----------
    .. [#Mey2006] Meyer, Böcker, "Optimum control for interior permanent magnet
       synchronous motors (IPMSM) in constant torque and flux weakening range," Proc.
       EPE-PEMC, 2006, https://doi.org/10.1109/EPEPEMC.2006.4778413

    .. [#Awa2018] Awan, Song, Saarakkala, Hinkkanen, "Optimal torque control of
       saturated synchronous motors: Plug-and-play method," IEEE Trans. Ind. Appl.,
       2018, https://doi.org/10.1109/TIA.2018.2862410

    .. [#Sar2026] Sarén, Hartikainen, Piippo, Hinkkanen, "Decoupled online feedforward
       generation of optimal references for saturated synchronous machine drives," 2026,
       https://arxiv.org/abs/2607.08528

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        i_s_max: float,
        psi_s_min: float | None = None,
        psi_s_max: float = inf,
        k_u: float = 0.9,
        k_mtpv: float = 0.9,
        alpha_ref: float = 2 * pi * 100,
    ) -> None:
        super().__init__(par, i_s_max, psi_s_min, psi_s_max, k_u, k_mtpv, alpha_ref)

        # Generate LUTs
        loci = ControlLoci(par)

        # MTPA locus
        mtpa = loci.compute_mtpa_locus(i_s_max)
        self.psi_s_mtpa = partial(np.interp, xp=mtpa.tau_M, fp=abs(mtpa.psi_s_dq))

        # Current limit, from the MTPV (if it exists at the current limit) to the MTPA
        mtpv = loci.compute_mtpv_locus(i_s_max)
        gamma_mtpv = phase(mtpv.i_s_dq[-1]) if mtpv is not None else np.nan
        gamma_range = (gamma_mtpv, phase(mtpa.i_s_dq[-1]))
        cl = loci.compute_const_current_locus(i_s_max, gamma_range)
        self.tau_M_cl = partial(np.interp, xp=abs(cl.psi_s_dq), fp=cl.tau_M)

        # MTPV limit at the flux references up to the MTPA flux at the current limit.
        # The MTPV locus is computed in current coordinates from zero flux, also beyond
        # the current limit, since the margin can limit the torque there, in steps of
        # about 5 % up to 100 times the current limit. Where the MTPV or the map ends or
        # the flux no longer increases, the table ends and the margin does not limit
        # beyond it. If the steps end first, the MTPV torque is held at its last value
        # beyond the table, which underestimates the MTPV limit but keeps the margin.
        psi_mtpv, tau_mtpv, tau_M_end = [0.0], [0.0], inf
        within = mtpv.i_s_dq[1:] if mtpv is not None else []
        i_s_abs = i_s_max * np.geomspace(1, 100, 95)[1:]
        beyond = (loci.compute_mtpv_current(float(i)) for i in i_s_abs)
        for i_s in chain(within, beyond):
            if np.isnan(i_s):
                if len(psi_mtpv) == 1:
                    continue  # No MTPV below the characteristic current
                break
            psi_s, tau_M = self._evaluate(i_s)
            if not abs(psi_s) > psi_mtpv[-1]:  # Also NaN
                break
            psi_mtpv.append(abs(psi_s))
            tau_mtpv.append(tau_M)
            if abs(psi_s) >= abs(mtpa.psi_s_dq[-1]):
                break
        else:
            tau_M_end = tau_mtpv[-1]
        if len(psi_mtpv) == 1:  # No MTPV
            tau_mtpv, tau_M_end = [inf], inf
        self.tau_M_mtpv = partial(np.interp, xp=psi_mtpv, fp=tau_mtpv, right=tau_M_end)

        # Zero torque: on the d axis at the minimum flux without PMs, zero current with
        # PMs
        if par.psi_f == 0:
            self.i_s_ref = complex(self.psi_s_min / par.incr_ind_mat(0j)[0, 0])

    def _get_mtpa_flux(self, tau_M_abs: float) -> float:
        return float(self.psi_s_mtpa(tau_M_abs))

    def _get_max_torque(self, psi_s_abs: float) -> float:
        tau_M_max = float(self.tau_M_cl(psi_s_abs))
        tau_M_mtpv = float(self.tau_M_mtpv(psi_s_abs))
        return min(tau_M_max, self.k_mtpv * tau_M_mtpv) if tau_M_mtpv > 0 else tau_M_max


# %%
class ReferenceGeneratorOnline(ReferenceGeneratorBase):
    """
    Optimal feedforward online reference generator for synchronous machines.

    This class computes the same references as `ReferenceGenerator`, but it tracks the
    MTPA, MTPV, and current-limit operating points online by tracking laws [#Sar2026]_
    instead of using precomputed lookup tables.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    i_s_max : float
        Maximum stator current (A).
    psi_s_min : float, optional
        Minimum stator flux (Vs), defaults to `par.psi_f`. It must be given for machines
        without PMs.
    psi_s_max : float, optional
        Maximum stator flux (Vs), defaults to `inf`.
    k_u : float, optional
        Voltage utilization factor, defaults to 0.9.
    k_mtpv : float, optional
        MTPV margin, defaults to 0.9.
    alpha_ref : float, optional
        Bandwidth of the reference tracking (rad/s), defaults to 2*pi*100.

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        i_s_max: float,
        psi_s_min: float | None = None,
        psi_s_max: float = inf,
        k_u: float = 0.9,
        k_mtpv: float = 0.9,
        alpha_ref: float = 2 * pi * 100,
    ) -> None:
        super().__init__(par, i_s_max, psi_s_min, psi_s_max, k_u, k_mtpv, alpha_ref)

        # Dynamic tracking states
        if self.par.psi_f == 0:  # SyRM
            self.gamma_limits = (0.25 * pi, 0.5 * pi)
            L_d0 = float(self.par.incr_ind_mat(0j)[0, 0])
            i_s_min = max(self.psi_s_min / L_d0 if L_d0 > 0 else 0.0, EPS * i_s_max)
            self.i_s_limits = (i_s_min, i_s_max)
        else:  # With PMs
            self.gamma_limits = (0.5 * pi, pi)
            self.i_s_limits = (0.0, i_s_max)

        def mtpv_cond(gamma: float) -> float:
            i_s = i_s_max * exp(1j * gamma)
            psi_s, _ = self._evaluate(i_s)
            L_s = self.par.incr_ind_mat(i_s)
            i_a = aux_current(psi_s, i_s, L_s)
            return (i_a * psi_s.conjugate()).real

        f0, f1 = mtpv_cond(self.gamma_limits[0]), mtpv_cond(self.gamma_limits[1])
        self.has_mtpv = f0 * f1 < 0  # MTPV within the current limit
        self.i_s_mtpv = 0j  # MTPV tracker state, used only with the MTPV
        if self.has_mtpv:
            res = root_scalar(mtpv_cond, bracket=self.gamma_limits, method="brentq")
            self.i_s_mtpv = complex(i_s_max * exp(1j * res.root))

        self.i_s_mtpa = self.i_s_limits[0] * exp(1j * self.gamma_limits[0])
        self.gamma_cl = 0.5 * sum(self.gamma_limits)  # Angle on the current limit
        # Zero torque at the minimum flux corresponds to pure d-axis current
        self.i_s_ref = complex(self.i_s_limits[0])

        # Evaluated for the references, reused by the tracker updates
        self._mtpa_state = self._evaluate(self.i_s_mtpa)
        self._mtpv_state = self._evaluate(self.i_s_mtpv)
        self._cl_state = self._evaluate(self._i_s_cl)

    @property
    def _i_s_cl(self) -> complex:
        """Current on the current limit at the tracked angle."""
        return self.i_s_limits[1] * exp(1j * self.gamma_cl)

    def _clip_state(self, i_s: complex, max_angle: float) -> complex:
        """Constrain the current magnitude and angle to the limits."""
        # The angle is measured from the middle of the range, so that an angle beyond
        # the range is clipped to the nearest limit also across the negative real axis
        mid = 0.5 * (self.gamma_limits[0] + max_angle)
        gamma = clip(mid + wrap(phase(i_s) - mid), self.gamma_limits[0], max_angle)
        return max(abs(i_s), self.i_s_limits[0]) * exp(1j * gamma)

    def _get_mtpa_flux(self, tau_M_abs: float) -> float:
        self._mtpa_state = self._evaluate(self.i_s_mtpa)
        return abs(self._mtpa_state[0])

    def _get_max_torque(self, psi_s_abs: float) -> float:
        self._cl_state = self._evaluate(self._i_s_cl)
        tau_M_max = abs(self._cl_state[1])
        if self.has_mtpv:
            self._mtpv_state = self._evaluate(self.i_s_mtpv)
            tau_M_mtpv = abs(self._mtpv_state[1])
            if tau_M_mtpv > 0:
                tau_M_max = min(tau_M_max, self.k_mtpv * tau_M_mtpv)
        return tau_M_max

    def _update_mtpa(self, T_s: float, tau_M_abs: float) -> None:
        """Update the MTPA tracker state."""
        psi_s, tau_M = self._mtpa_state
        if abs(psi_s) > 0:
            L_s = self.par.incr_ind_mat(self.i_s_mtpa)
            L_delta = 0.5 * ((L_s[0, 0] - L_s[1, 1]) + 1j * (L_s[1, 0] + L_s[0, 1]))
            psi_a = aux_flux(self.i_s_mtpa, psi_s, L_s)
            phi_a = psi_a + 2 * L_delta * self.i_s_mtpa.conjugate()

            den = (psi_a * phi_a.conjugate()).real
            if den != 0:
                err_tau = (tau_M_abs - tau_M) / (1.5 * self.par.n_p)
                err_mtpa = (psi_a * self.i_s_mtpa.conjugate()).real
                err = (1j * phi_a * err_tau - psi_a * err_mtpa) / den
                self.i_s_mtpa += T_s * self.alpha_ref * err

    def _update_mtpv(self, T_s: float, psi_s_ref: float) -> None:
        """Update the MTPV tracker state."""
        # Tracks the current vector satisfying the MTPV condition for a given flux
        psi_s, _ = self._mtpv_state
        psi_s_abs = abs(psi_s)
        if psi_s_abs > 0:
            L_s = self.par.incr_ind_mat(self.i_s_mtpv)
            det_L = L_s[0, 0] * L_s[1, 1] - L_s[0, 1] ** 2
            L_delta = 0.5 * ((L_s[0, 0] - L_s[1, 1]) + 1j * (L_s[1, 0] + L_s[0, 1]))
            L_psi = mat_vec(L_s, psi_s)
            ell = L_psi / psi_s_abs
            i_a = L_psi / det_L - self.i_s_mtpv
            j_a = i_a + 2 * (L_delta / det_L) * psi_s.conjugate()
            phi_e = mat_vec(L_s, j_a)

            den = (ell * phi_e.conjugate()).imag
            if den != 0:
                err_psi = psi_s_ref - psi_s_abs
                err_mtpv = (i_a * psi_s.conjugate()).real
                err = 1j * (phi_e * err_psi + ell * err_mtpv) / den
                self.i_s_mtpv += T_s * self.alpha_ref * err

    def _update_lim(self, T_s: float, psi_s_ref: float) -> None:
        """Update the current-limit tracker state."""
        # Tracks the angle on the current limit that provides the requested flux, with
        # the Newton step limited to one radian. The flux magnitude decreases with the
        # angle in the tracked range. Its derivative vanishes on the d axis (on the q
        # axis for machines without PMs), so it is bounded away from zero.
        psi_s, _ = self._cl_state
        psi_s_abs = abs(psi_s)
        if psi_s_abs > 0:
            i_s = self._i_s_cl
            L_s = self.par.incr_ind_mat(i_s)
            ell = mat_vec(L_s, psi_s) / psi_s_abs
            den = min((ell * i_s.conjugate()).imag, -EPS * psi_s_abs)
            err = clip((psi_s_ref - psi_s_abs) / den, -1.0, 1.0)
            self.gamma_cl += T_s * self.alpha_ref * err

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update the tracking states."""
        max_angle = self.gamma_limits[1]
        self._update_mtpa(ref.T_s, abs(ref.tau_M))
        self.i_s_mtpa = self._clip_state(self.i_s_mtpa, max_angle)
        if self.has_mtpv:
            self._update_mtpv(ref.T_s, ref.psi_s)
            self.i_s_mtpv = self._clip_state(self.i_s_mtpv, max_angle)
            max_angle = phase(self.i_s_mtpv)
        self._update_lim(ref.T_s, ref.psi_s)
        self.gamma_cl = clip(self.gamma_cl, self.gamma_limits[0], max_angle)
        super().update(ref, fbk)
