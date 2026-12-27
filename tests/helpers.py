"""
Machine parameters and helper functions shared by the tests.

[Tuo2010] Tuovinen, Hinkkanen, Luomi, "Modeling of saturation due to main and leakage
flux interaction in induction machines," IEEE Trans. Ind. Appl., 2010,
https://doi.org/10.1109/TIA.2010.2045210

[Qu2012] Qu, Ranta, Hinkkanen, Luomi, "Loss-minimizing flux level control of induction
motor drives," IEEE Trans. Ind. Appl., 2012, https://doi.org/10.1109/TIA.2012.2190818

[Mol2020] Mölsä, Saarakkala, Hinkkanen, Arkkio, Routimo, "A dynamic model for saturated
induction machines with closed rotor slots and deep bars," IEEE Trans. Energy Convers.,
2020, https://doi.org/10.1109/TEC.2019.2950810

[Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill identification of
an induction motor model including deep-bar and saturation characteristics," IEEE Trans.
Ind. Appl., 2021, https://doi.org/10.1109/TIA.2021.3089458

"""

from dataclasses import MISSING, fields, make_dataclass
from inspect import signature
from math import pi
from typing import Any

import numpy as np
from scipy.integrate import trapezoid

import motulator.drive.control.sm as sm_control
from motulator.common.model import Subsystem, ThreePhaseSource
from motulator.drive import model
from motulator.drive.control import im as im_control
from motulator.drive.utils import BaseValues, NominalValues, StatorInductance
from motulator.drive.utils._parameters import inv_gamma_pars


def ipmsm_par(G_c: float = 0.0) -> model.SynchronousMachinePars:
    """Parameters of the 2.2-kW IPMSM."""
    return model.SynchronousMachinePars(
        n_p=3, R_s=3.6, L_d=0.036, L_q=0.051, psi_f=0.545, G_c=G_c
    )


def syrm_par() -> model.SynchronousMachinePars:
    """Parameters of the 6.7-kW SyRM of the example plot_7kw_syrm_cvc.py."""
    return model.SynchronousMachinePars(
        n_p=2, R_s=0.54, L_d=41.5e-3, L_q=6.2e-3, psi_f=0
    )


def im_par(G_c: float = 0.0) -> model.InductionMachineInvGammaPars:
    """Inverse-Γ parameters of the 2.2-kW induction machine."""
    return model.InductionMachineInvGammaPars(
        n_p=2, R_s=3.7, R_R=2.1, L_sgm=0.021, L_M=0.224, G_c=G_c
    )


def im_sat_par() -> model.InductionMachinePars:
    """Γ-model parameters of the 2.2-kW induction machine with the main-flux saturation
    of the examples, based on the measured data in [Qu2012]."""
    return model.InductionMachinePars(
        n_p=2,
        R_s=3.7,
        R_r=2.5,
        L_ell=0.023,
        L_s=StatorInductance(L_su=0.34, c=1 / 0.84, S=7),
    )


class OwnObserver:
    """Own observer, which has only the attributes of the interface and gives only the
    required signals. They come from the built-in `observer`."""

    def __init__(self, observer: Any, sensorless: bool = True) -> None:
        self._observer = observer
        self.sensorless = sensorless
        self.updates = 0

    def compute_output(self, u_c_ab: complex | None, meas: Any) -> Any:
        self._out = self._observer.compute_output(u_c_ab, meas)
        names = [f.name for f in fields(self._out) if f.default is MISSING]
        return type(self._out)(**{name: getattr(self._out, name) for name in names})

    def update(self, T_s: float, out: Any) -> None:
        self._observer.update(T_s, self._out)
        self.updates += 1


class OwnReferenceGenerator:
    """Own reference generator, which has only the methods of the interfaces. The
    references come from the built-in `reference_gen`, and `own` is an own signal."""

    def __init__(self, reference_gen: Any) -> None:
        self._reference_gen = reference_gen
        self.updates = 0

    def _add_own_signal(self, ref: Any) -> Any:
        own_type = make_dataclass(
            "OwnReferences", [("own", float, 0.0)], bases=(type(ref),)
        )
        return own_type(**vars(ref))

    def compute_flux_and_torque_refs(self, *args: Any) -> Any:
        return self._add_own_signal(
            self._reference_gen.compute_flux_and_torque_refs(*args)
        )

    def compute_current_ref(self, *args: Any) -> Any:
        return self._add_own_signal(self._reference_gen.compute_current_ref(*args))

    def update(self, ref: Any, fbk: Any) -> None:
        self._reference_gen.update(ref, fbk)
        self.updates += 1


class OwnControlLaw:
    """Own control law, which has only the attributes of the interface. They come from
    the built-in `control_law`."""

    def __init__(self, control_law: Any) -> None:
        self._control_law = control_law
        self.k_comp = control_law.k_comp
        self.updates = 0

    def compute_output(self, ref: Any, fbk: Any) -> complex:
        return self._control_law.compute_output(ref, fbk)

    def update(self, ref: Any, fbk: Any) -> None:
        self._control_law.update(ref, fbk)
        self.updates += 1


def assert_arguments_stored(cls: Any, **kwargs: Any) -> Any:
    """Create an object of `cls` with all the constructor arguments given, check that it
    keeps them as attributes of the same name, and return it. The parameters `par` of an
    induction machine are kept as the Γ-model parameters."""
    assert set(signature(cls.__init__).parameters) - {"self"} == set(kwargs)
    obj = cls(**kwargs)
    if hasattr(kwargs.get("par"), "gamma_pars"):
        kwargs["par"] = kwargs["par"].gamma_pars()
    assert {name: getattr(obj, name) for name in kwargs} == kwargs
    return obj


BASE = BaseValues.from_nominal(NominalValues(U=400, I=5, f=50, P=2.2e3))


# Per-unit parameters L_su, L_ellu, alpha, beta, gamma, and a of the mutual saturation
# model (12) of [Tuo2010], fitted to the data of the 2.2-kW machine (Table I)
TUO2010 = (2.28, 0.216, 0.383, 0.511, 3.20, 7.5)


def mutual_saturation_map(psi_s: Any, psi_r: Any) -> tuple[Any, Any]:
    """Mutual saturation model (12) of [Tuo2010]."""
    L_su, L_ellu, alpha, beta, gamma, a = TUO2010
    psi_ell = psi_r - psi_s
    x, y = np.abs(psi_s) / BASE.psi, np.abs(psi_ell) / BASE.psi
    k_m = 1 + alpha * x**a + gamma * L_su / 2 * x * y**2
    k_r = 1 + beta * y + gamma * L_ellu / 3 * x**3
    i_r = k_r * psi_ell / (L_ellu * BASE.L)
    return k_m * psi_s / (L_su * BASE.L) - i_r, i_r


def im_mutual_par() -> model.SaturatedInductionMachinePars:
    """Parameters of the 2.2-kW induction machine with the mutual saturation model, as
    in the example of `SaturatedInductionMachinePars`."""
    return model.SaturatedInductionMachinePars(
        n_p=2,
        R_s=0.0628 * BASE.Z,
        R_r=0.0433 * BASE.Z,
        current_map_fcn=mutual_saturation_map,
    )


def im_mutual_gamma_par() -> model.InductionMachinePars:
    """Γ-model parameters of `im_mutual_par` for the control. The stator inductance is
    given by the no-load curve of the map, and the leakage inductance is that at no load
    at the base flux."""
    L_su, L_ellu, alpha, _, gamma, a = TUO2010
    par = im_mutual_par()
    return model.InductionMachinePars(
        n_p=par.n_p,
        R_s=par.R_s,
        R_r=par.R_r,
        L_ell=L_ellu / (1 + gamma * L_ellu / 3) * BASE.L,
        L_s=StatorInductance(L_su=L_su * BASE.L, c=alpha ** (-1 / a) * BASE.psi, S=a),
    )


def im_deep_bar_par() -> model.InductionMachinePars:
    """Parameters of the 5.6-kW deep-bar induction machine of [Mol2021], as in the
    example plot_6kw_im_deep_bars_dol.py."""
    return model.InductionMachinePars(
        n_p=2,
        R_s=0.93,
        R_r=model.CageImpedance(R=[0.64, 2.1], L=[3.6e-3]),
        L_ell=12.4e-3,
        L_s=StatorInductance(L_su=0.1857, c=1.4, S=6),
    )


def im_rect_bar_par(N: int = 6) -> model.InductionMachinePars:
    """Parameters of the 5.6-kW induction machine of [Mol2020] (Table I), with the
    ladder of `N` rectangular bars, the unsaturated stator inductance, and the fully
    saturated inductance of the slot bridges."""
    cage = model.CageImpedance.from_rectangular_bars(R_0=0.16, L_0=6e-3, N=N)
    return model.InductionMachinePars(n_p=2, R_s=1.0, R_r=cage, L_ell=15e-3, L_s=0.18)


def op_par(
    par: im_control.BaseInductionMachineControlPars, psi_s: float
) -> im_control.InductionMachineInvGammaPars:
    """Inverse-Γ parameters of the control systems at the stator flux magnitude."""
    gamma_par = par.gamma_pars()
    return inv_gamma_pars(gamma_par, gamma_par.cage, psi_s)


def position_sensor() -> model.DriveSensors:
    """Sensors of a sensored synchronous machine drive."""
    return model.DriveSensors(theta_M=model.Sensor())


def sm_drive(
    par: model.SynchronousMachinePars | None = None,
    mechanics: Subsystem | None = None,
    converter: model.VoltageSourceConverter | None = None,
    **kwargs: Any,
) -> model.Drive:
    """Drive of the synchronous machine of `par`, by default the 2.2-kW IPMSM, with the
    inertia of 0.015 kgm² and the DC-bus voltage of 540 V unless `mechanics` and
    `converter` are given. The keyword arguments, e.g., the sensors and the DC bus, are
    passed to `Drive`."""
    return model.Drive(
        model.SynchronousMachine(par or ipmsm_par()),
        mechanics or model.MechanicalSystem(J=0.015),
        converter or model.VoltageSourceConverter(u_dc=540),
        **kwargs,
    )


def im_drive(
    par: model.BaseInductionMachinePars | None = None, **kwargs: Any
) -> model.Drive:
    """Drive of the induction machine of `par`, by default the 2.2-kW machine of
    `im_par`, with the inertia of 0.015 kgm² and the DC-bus voltage of 540 V. The
    keyword arguments, e.g., the sensors, are passed to `Drive`."""
    return model.Drive(
        model.InductionMachine(par or im_par()),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
        **kwargs,
    )


def speed_control(
    vector_ctrl: sm_control.VectorController, J: float = 0.015
) -> sm_control.VectorControlSystem:
    """Vector control system with the speed controller of the bandwidth 2*pi*4 rad/s
    for the inertia `J` (kgm²)."""
    return sm_control.VectorControlSystem(
        vector_ctrl, sm_control.SpeedController(J=J, alpha_s=2 * pi * 4)
    )


def ipmsm_cvc(
    sensorless: bool = True, discrete: bool = False, T_s: float = 125e-6
) -> sm_control.VectorControlSystem:
    """Current-vector control of the 2.2-kW IPMSM with the speed controller."""
    par = ipmsm_par()
    reference_gen = sm_control.ReferenceGenerator(par, i_s_max=6.5)
    current_ctrl = (
        sm_control.DiscreteCurrentController(par, T_s=T_s)
        if discrete
        else sm_control.CurrentController(par)
    )
    observer = sm_control.SpeedFluxObserver(par, sensorless=sensorless, T_s=T_s)
    return speed_control(
        sm_control.CurrentVectorController(
            par, reference_gen, current_ctrl=current_ctrl, observer=observer, T_s=T_s
        )
    )


U_NOM = np.sqrt(2 / 3) * 400  # Peak phase voltage of the grid
W_NOM = 2 * pi * 50
Z_BASE = U_NOM / (np.sqrt(2) * 14.5)  # Base impedance of a 10-kVA converter
L_BASE = Z_BASE / W_NOM


def grid_source() -> ThreePhaseSource:
    """Voltage source of the 400-V, 50-Hz grid."""
    return ThreePhaseSource(w_g=W_NOM, e_g=U_NOM)


def time_average(x: np.ndarray, t: np.ndarray, t_start: float) -> float:
    """Average over the unevenly spaced samples after `t_start`."""
    end = t > t_start
    return float(trapezoid(x[end], t[end]) / (t[end][-1] - t[end][0]))
