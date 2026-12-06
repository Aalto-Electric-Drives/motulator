"""
Machine parameters and helper functions shared by the tests.

[Tuo2010] Tuovinen, Hinkkanen, Luomi, "Modeling of saturation due to main and leakage
flux interaction in induction machines," IEEE Trans. Ind. Appl., 2010,
https://doi.org/10.1109/TIA.2010.2045210

[Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill identification of
an induction motor model including deep-bar and saturation characteristics," IEEE Trans.
Ind. Appl., 2021, https://doi.org/10.1109/TIA.2021.3089458

"""

from typing import Any

import numpy as np
from scipy.integrate import trapezoid

from motulator.drive import model
from motulator.drive.control import im as im_control
from motulator.drive.utils import BaseValues, NominalValues, StatorInductance
from motulator.drive.utils._parameters import inv_gamma_pars


def ipmsm_par(G_c: float = 0.0) -> model.SynchronousMachinePars:
    """Parameters of the 2.2-kW IPMSM."""
    return model.SynchronousMachinePars(
        n_p=3, R_s=3.6, L_d=0.036, L_q=0.051, psi_f=0.545, G_c=G_c
    )


def im_par(G_c: float = 0.0) -> model.InductionMachineInvGammaPars:
    """Inverse-Γ parameters of the 2.2-kW induction machine."""
    return model.InductionMachineInvGammaPars(
        n_p=2, R_s=3.7, R_R=2.1, L_sgm=0.021, L_M=0.224, G_c=G_c
    )


def im_sat_par() -> model.InductionMachinePars:
    """Γ-model parameters of the 2.2-kW induction machine with the main-flux saturation
    of the examples."""
    return model.InductionMachinePars(
        n_p=2,
        R_s=3.7,
        R_r=2.5,
        L_ell=0.023,
        L_s=StatorInductance(L_su=0.34, c=1 / 0.84, S=7),
    )


BASE = BaseValues.from_nominal(NominalValues(U=400, I=5, f=50, P=2.2e3))


def mutual_saturation_map(psi_s: Any, psi_r: Any) -> tuple[Any, Any]:
    """Mutual saturation model (12) of [Tuo2010], with the per-unit parameters fitted to
    the experimental data of the 2.2-kW machine (Table I)."""
    L_su, L_ellu, alpha, beta, gamma, a = 2.28, 0.216, 0.383, 0.511, 3.20, 7.5
    psi_ell = psi_r - psi_s
    x, y = np.abs(psi_s) / BASE.psi, np.abs(psi_ell) / BASE.psi
    k_m = 1 + alpha * x**a + gamma * L_su / 2 * x * y**2
    k_r = 1 + beta * y + gamma * L_ellu / 3 * x**3
    i_r = k_r * psi_ell / (L_ellu * BASE.L)
    return k_m * psi_s / (L_su * BASE.L) - i_r, i_r


def im_deep_bar_par() -> model.InductionMachinePars:
    """Parameters of the 5.6-kW deep-bar induction machine of [Mol2021], as in the
    example plot_6kw_im_deep_bars_dol.py."""
    return model.InductionMachinePars(
        n_p=2,
        R_s=0.93,
        R_r=model.CageImpedance(R=[0.64, 2.1], L=[3.6e-3]),
        L_ell=12.4e-3,
        L_s=lambda psi: 0.1857 / (1 + (psi / 1.4) ** 6),
    )


def im_mutual_par() -> model.SaturatedInductionMachinePars:
    """Parameters of the 2.2-kW induction machine with the mutual saturation model, as
    in the example of `SaturatedInductionMachinePars`."""
    return model.SaturatedInductionMachinePars(
        n_p=2,
        R_s=0.0628 * BASE.Z,
        R_r=0.0433 * BASE.Z,
        current_map_fcn=mutual_saturation_map,
    )


def op_par(
    par: im_control.BaseInductionMachineControlPars, i_s: complex, psi_r: complex
) -> im_control.InductionMachineInvGammaPars:
    """Inverse-Γ parameters of the control systems at an operating point."""
    return inv_gamma_pars(par, par.cage, psi_r, par.linearize_hybrid_map(i_s, psi_r))


def time_average(x: np.ndarray, t: np.ndarray, t_start: float) -> float:
    """Average over the unevenly spaced samples after `t_start`."""
    end = t > t_start
    return float(trapezoid(x[end], t[end]) / (t[end][-1] - t[end][0]))
