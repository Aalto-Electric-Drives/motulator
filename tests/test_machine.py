"""Tests for the machine models."""

from dataclasses import astuple
from math import pi
from typing import Any

import numpy as np
import pytest
from helpers import (
    im_drive,
    im_mutual_par,
    im_par,
    im_rect_bar_par,
    im_sat_par,
    mutual_saturation_map,
    op_par,
)

import motulator.drive.control.im as im_control
from motulator.drive import model, utils
from motulator.drive.control._im_observers import _RotorCage


def set_im_operating_point(machine: model.InductionMachine, w_M: float = 50.0) -> None:
    """Set an operating point with nonparallel fluxes."""
    machine.state.psi_s_dq, machine.state.psi_r_dq = 0.9 + 0.5j, 0.6 + 0.7j
    machine.state.theta_m = 0.4
    machine.inp.u_s_ab, machine.inp.w_M = 100 + 200j, w_M
    machine.set_outputs(0.0)


def assert_ac_port(machine: model.InductionMachine) -> None:
    """
    Check that the AC port gives the stator current derivative.

    The derivative in stator coordinates is compared with the derivative along the state
    derivatives of the model.

    """
    port = machine.compute_ac_port()
    assert port.i == pytest.approx(machine.out.i_s_ab)
    u = machine.inp.u_s_ab - port.e
    h = 1e-6
    state, d_state = np.array(machine.get_states()), np.array(machine.rhs(0.0))
    i_s_ab = []
    for step in (h, -h, 0.0):
        machine.set_states(list(state + step * d_state), 0)
        machine.set_outputs(0.0)
        i_s_ab.append(machine.out.i_s_ab)
    d_i_s = (i_s_ab[0] - i_s_ab[1]) / (2 * h)
    assert port.Y @ [u.real, u.imag] == pytest.approx(
        [d_i_s.real, d_i_s.imag], rel=1e-5
    )


def test_im_gamma_and_inverse_gamma_models() -> None:
    """
    The Γ parameters and their inverse-Γ parameters give the same machine model.

    The inverse-Γ parameters are converted back to the Γ parameters.

    """
    par = model.InductionMachinePars(
        n_p=2, R_s=3.7, R_r=2.5, L_ell=0.023, L_s=0.245, G_c=0.02
    )
    gamma = 0.245 / (0.245 + 0.023)  # Magnetic coupling factor
    par_inv = model.InductionMachineInvGammaPars(
        n_p=2, R_s=3.7, R_R=gamma**2 * 2.5, L_sgm=gamma * 0.023, L_M=gamma * 0.245
    )
    par_inv.G_c = 0.02
    machines = [model.InductionMachine(par), model.InductionMachine(par_inv)]
    for machine, k in zip(machines, [1, gamma], strict=True):
        set_im_operating_point(machine)
        machine.state.psi_r_dq *= k
        machine.set_outputs(0.0)
    ref, mdl = machines
    assert mdl.out.i_s_ab == pytest.approx(ref.out.i_s_ab)
    assert mdl.out.tau_M == pytest.approx(ref.out.tau_M)
    assert mdl.out.i_r_dq * gamma == pytest.approx(ref.out.i_r_dq)
    d_psi_s, d_psi_r, d_theta_m = ref.rhs(0.0)
    assert mdl.rhs(0.0) == pytest.approx([d_psi_s, gamma * d_psi_r, d_theta_m])
    assert astuple(par_inv.gamma_pars()) == pytest.approx(astuple(par))


def test_im_current_map_of_scalar_inductances() -> None:
    """
    A current map built of the scalar inductances gives the same machine model.

    The machine model is compared with that of the Γ-model parameters.

    """

    def L_s(psi: float) -> float:
        return 0.34 / (1 + (0.84 * psi) ** 7)

    def current_map(psi_s: Any, psi_r: Any) -> tuple[Any, Any]:
        i_r = (psi_r - psi_s) / 0.023
        return psi_s / L_s(abs(psi_s)) - i_r, i_r

    kwargs: dict[str, Any] = {"n_p": 2, "R_s": 3.7, "R_r": 2.5}
    pars = [
        model.InductionMachinePars(**kwargs, L_ell=0.023, L_s=L_s),
        model.SaturatedInductionMachinePars(**kwargs, current_map_fcn=current_map),
    ]
    machines = [model.InductionMachine(par) for par in pars]
    for machine in machines:
        set_im_operating_point(machine)
    ref, mdl = machines
    assert astuple(mdl.out) == pytest.approx(astuple(ref.out), rel=1e-12)
    assert mdl.rhs(0.0) == pytest.approx(ref.rhs(0.0), rel=1e-12)
    port, port_ref = mdl.compute_ac_port(), ref.compute_ac_port()
    assert port.e == pytest.approx(port_ref.e, rel=1e-6)
    assert port.Y == pytest.approx(port_ref.Y, rel=1e-6)


def test_im_current_map_with_mutual_saturation() -> None:
    """
    The torque and the AC port are consistent with a reciprocal current map.

    The main flux and the leakage flux saturate each other. The torque equals the torque
    computed from the rotor quantities, and the AC port gives the stator current
    derivative. The time series are computed with the same map.

    """
    par = im_mutual_par()
    machine = model.InductionMachine(par)
    set_im_operating_point(machine)
    i_r, psi_r = machine.out.i_r_dq, machine.state.psi_r_dq
    tau_M = -1.5 * par.n_p * np.imag(i_r * np.conj(psi_r))
    assert machine.out.tau_M == pytest.approx(tau_M)
    assert_ac_port(machine)

    mdl = im_drive(par)
    est_par = im_par()
    reference_gen = im_control.FluxReferenceGenerator(est_par, 1.04, i_s_max=10.6)
    vhz_ctrl = im_control.ObserverBasedVHzController(est_par, reference_gen)
    ctrl = im_control.VHzControlSystem(vhz_ctrl, slew_rate=2 * pi * 120)
    ctrl.set_speed_ref(50.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)
    assert res.success
    ts = res.mdl.machine
    i_s_dq, i_r_dq = mutual_saturation_map(ts.psi_s_dq, ts.psi_r_dq)
    assert ts.i_s_dq == pytest.approx(i_s_dq)
    assert ts.i_r_dq == pytest.approx(i_r_dq)
    assert ts.i_s_ab == pytest.approx(ts.exp_j_theta_m * ts.i_s_dq)
    assert ts.psi_c.shape == (res.mdl.t.size, 0)  # The cage is a resistance


@pytest.mark.parametrize("magnetics", ["inv_gamma", "gamma"])
def test_im_control_flux_maps(magnetics: str) -> None:
    """
    The stator flux of the control systems inverts the magnetic map.

    The stator flux is a function of the stator current and the rotor flux. The rotor
    flux as a function of the stator current and the stator flux inverts this function
    in turn.

    """
    par = {"inv_gamma": im_par(), "gamma": im_sat_par()}[magnetics].gamma_pars()
    for i_s, psi_r in [(3 - 2j, 0.6 + 0.7j), (6 + 4j, -1.1j), (2 + 1j, 0j), (0j, 0j)]:
        psi_s = par.psi_s(i_s, psi_r)
        i_s_map, _, _ = par.magnetic_map(psi_s, psi_r, 1)
        assert i_s_map == pytest.approx(i_s, rel=1e-9)
        assert par.psi_r(i_s, psi_s) == pytest.approx(psi_r, rel=1e-9)


def test_im_inv_gamma_pars() -> None:
    """
    The inverse-Γ parameters of the saturated Γ model are its chord parameters.

    The chord parameters are those at the stator flux magnitude.

    """
    par = im_sat_par()
    L_ell, R_r, L_s = par.L_ell, par.R_r, par.L_s
    assert callable(L_s) and not isinstance(R_r, model.CageImpedance)
    for psi in (0.3, 1.0, 1.3):
        inv = op_par(par, psi)
        gamma = L_s(psi) / (L_s(psi) + L_ell)
        assert inv.L_sgm == pytest.approx(gamma * L_ell, rel=1e-12)
        assert inv.L_M == pytest.approx(gamma * L_s(psi), rel=1e-12)
        assert inv.R_R == pytest.approx(gamma**2 * R_r, rel=1e-12)


def test_im_cage_impedance() -> None:
    """
    The ladder of rectangular bars approaches the bar impedance (6) of [Mol2020].

    The ladder of `im_rect_bar_par` equals the second-order impedance (8) and approaches
    the bar impedance as its order increases. Elements that are not physical are
    rejected.

    """
    R_0, L_0 = 0.16, 6e-3
    s = 2j * pi * np.array([1.0, 50.0, 150.0])
    Z_2 = (15 * (L_0 * s) ** 2 + 140 * L_0 * R_0 * s + 105 * R_0**2) / (
        (L_0 * s) ** 2 + 35 * L_0 * R_0 * s + 105 * R_0**2
    )
    cage = model.CageImpedance.from_rectangular_bars(R_0, L_0, 2)
    assert cage.Z(s) == pytest.approx(R_0 * Z_2)
    assert [x.size for x in model.CageImpedance([R_0]).foster_form()] == [0, 0]
    x = np.sqrt(3 * L_0 / R_0 * s)
    cage = model.CageImpedance.from_rectangular_bars(R_0, L_0, 100)
    assert cage.Z(s) == pytest.approx(R_0 * x / np.tanh(x))
    # The Foster form has the same impedance, and its inductances sum up to L_0, also
    # for an ill-conditioned ladder, one branch of which rounds to zero and is left out
    for par in (cage, model.CageImpedance([1, 1e-3, 1e3, 1e-3], [1e-2, 1e-3, 1e3])):
        R_f, L_f = par.foster_form()
        Z_f = par.R[0] + np.sum(
            s[:, None] * L_f * R_f / (R_f + s[:, None] * L_f), axis=1
        )
        assert Z_f == pytest.approx(par.Z(s), rel=1e-12)
        assert np.sum(L_f) == pytest.approx(par.L[0], rel=1e-12)
        assert np.all(R_f > 0)
    assert R_f.size == 2
    with pytest.raises(ValueError, match="one more"):
        model.CageImpedance([R_0], [L_0])
    with pytest.raises(ValueError, match="R must be"):
        model.CageImpedance([-R_0])
    # A zero resistance inside the ladder would short-circuit an inductance
    with pytest.raises(ValueError, match="R must be"):
        model.CageImpedance([R_0, 0.0], [L_0])
    with pytest.raises(ValueError, match="L must be"):
        model.CageImpedance([R_0, R_0], [0.0])
    assert model.CageImpedance([0.0]).Z(0j) == 0


def test_im_cage_flux() -> None:
    """
    In the steady state, the DC resistance alone drives the cage flux.

    The predicted rotor flux of the observer stays constant, also if the fastest
    branches decay within the sampling period.

    """
    par = im_rect_bar_par().R_r
    assert isinstance(par, model.CageImpedance)
    T_s, w, i_r = 250e-6, 10.0, 5 - 10j
    cage = _RotorCage(par)
    psi_r = 1j * complex(par.Z(1j * w)) * i_r / w
    for _ in range(2000):
        cage.predict_flux(T_s, w, psi_r, i_r)
    assert par.R[0] * i_r + 1j * w * cage.flux(psi_r) == pytest.approx(0, abs=1e-9)
    assert cage.predict_flux(T_s, w, psi_r, i_r) == pytest.approx(psi_r)


def test_im_stator_inductance() -> None:
    """
    The flux linkage of the stator inductance inverts the magnetizing current.

    The stator inductance is saturable, and the incremental inductance is the derivative
    of its flux linkage.

    """
    L_s = im_sat_par().L_s
    assert isinstance(L_s, utils.StatorInductance)
    psi = np.array([-1.5, -0.2, 0.0, 0.8, 1.4, 2.0])
    np.testing.assert_allclose(L_s.flux(psi / L_s(psi)), psi, atol=1e-12)
    i, di = 5.0, 1e-6
    dpsi = L_s.flux(i + di) - L_s.flux(i - di)
    assert dpsi / (2 * di) == pytest.approx(L_s.incremental(L_s.flux(i)), rel=1e-6)
    # The flux linkage is solved also for a steep saturation
    L_s = utils.StatorInductance(L_su=0.34, c=1.0, S=80)
    i = np.array([-60.0, 1e-3, 30.0, 1e3])
    np.testing.assert_allclose(L_s.flux(i) / L_s(L_s.flux(i)), i, rtol=1e-12)


def test_im_deep_bars() -> None:
    """
    The machine model with the cage impedance has the correct stator impedance.

    At standstill, the stator impedance with the cage impedance `Z_c` is
    ``R_s + s*L_s || (s*L_ell + Z_c)``. The Γ-model parameters with the cage give the
    same model, and their inverse-Γ parameters are those of the DC equivalent of the
    cage. In a simulation, the cage fluxes are in the time series.

    """
    par_gamma = im_rect_bar_par(N=2)
    R_s, L_s, L_ell, cage = par_gamma.R_s, par_gamma.L_s, par_gamma.L_ell, par_gamma.R_r
    assert isinstance(L_s, float) and isinstance(cage, model.CageImpedance)
    R_dc, L_dc = cage.R[0], cage.L[0]  # DC resistance and inductance of the cage

    def current_map(psi_s: Any, psi_r: Any) -> tuple[Any, Any]:
        i_r = (psi_r - psi_s) / L_ell
        return psi_s / L_s - i_r, i_r

    par = model.SaturatedInductionMachinePars(
        n_p=2, R_s=R_s, R_r=cage, current_map_fcn=current_map
    )
    machine = model.InductionMachine(par)
    n = len(machine.get_states())
    assert n == 5

    def evaluate(state: Any, u_s_ab: complex) -> tuple[np.ndarray, complex]:
        machine.set_states(list(state), 0)
        machine.inp.u_s_ab = u_s_ab
        machine.set_outputs(0.0)
        return np.array(machine.rhs(0.0)), machine.out.i_s_ab

    # The model is linear at standstill, so its matrices are obtained column by column
    unit = np.eye(n, dtype=complex)
    A = np.column_stack([evaluate(x, 0j)[0] for x in unit])
    C = np.array([evaluate(x, 0j)[1] for x in unit])
    B = evaluate(np.zeros(n), 1 + 0j)[0]
    for f in (2.0, 50.0, 500.0):
        s = 2j * pi * f
        Z_r = s * L_ell + cage.Z(s)
        Z = R_s + s * L_s * Z_r / (s * L_s + Z_r)
        assert C @ np.linalg.solve(s * unit - A, B) == pytest.approx(1 / Z)

    par_dc = model.InductionMachinePars(
        n_p=2, R_s=R_s, R_r=R_dc, L_ell=L_ell + L_dc, L_s=L_s
    )
    inv_gamma, inv_dc = (op_par(p, 0.9) for p in (par_gamma, par_dc))
    assert astuple(inv_gamma) == pytest.approx(astuple(inv_dc))
    machine_gamma = model.InductionMachine(par_gamma)
    state = [0.9 + 0.5j, 0.6 + 0.7j, 0.4, 1e-3 - 2e-3j, 3e-3 + 1e-3j]
    for m in (machine, machine_gamma):
        m.set_states(state, 0)
        m.inp.u_s_ab, m.inp.w_M = 100 + 200j, 50.0
        m.set_outputs(0.0)
    assert machine_gamma.rhs(0.0) == pytest.approx(machine.rhs(0.0))

    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.05),
        model.VoltageSourceConverter(u_dc=650),
    )
    est_par = im_control.InductionMachineInvGammaPars(
        n_p=2, R_s=R_s, R_R=R_dc, L_sgm=L_ell + L_dc, L_M=L_s
    )
    reference_gen = im_control.FluxReferenceGenerator(
        est_par, psi_s_nom=1.0, i_s_max=30
    )
    vhz_ctrl = im_control.ObserverBasedVHzController(est_par, reference_gen)
    ctrl = im_control.VHzControlSystem(vhz_ctrl, slew_rate=2 * pi * 120)
    ctrl.set_speed_ref(50.0)
    mdl.mechanics.set_external_load_torque(20.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.8)
    assert res.success
    ts = res.mdl.machine
    assert ts.psi_c.shape == (res.mdl.t.size, 2)
    assert np.mean(ts.tau_M[res.mdl.t > 0.7]) == pytest.approx(20.0, rel=0.05)
    # At the slip frequency, the rotor current flows mainly through the first inductance
    assert abs(ts.psi_c[-1, 0]) == pytest.approx(L_dc * abs(ts.i_r_dq[-1]), rel=0.1)


@pytest.mark.parametrize("w_M", [-120.0, 0.0, 50.0])
def test_im_spatial_harmonics(w_M: float) -> None:
    """
    The machine model fulfills the power balance with spatial harmonics.

    With a magnetic map that depends on the rotor angle, the AC port also gives the
    stator current derivative. Both hold also at standstill and in the reverse
    direction. The map is synthetic: the inverse leakage inductance of the Γ model
    varies with the rotor angle.

    """
    R_s, R_r, L_s, L_ell, eps, n = 3.7, 2.5, 0.245, 0.023, 0.1, 18

    def energy(psi_s: complex, psi_r: complex, theta_m: float) -> float:
        k = 1 + eps * np.cos(n * theta_m)
        return abs(psi_s) ** 2 / (2 * L_s) + k * abs(psi_r - psi_s) ** 2 / (2 * L_ell)

    def magnetic_map(
        psi_s: Any, psi_r: Any, exp_j_theta_m: Any
    ) -> tuple[Any, Any, Any]:
        i_r = (1 + eps * np.real(exp_j_theta_m**n)) * (psi_r - psi_s) / L_ell
        i_s = psi_s / L_s - i_r
        # Derivative of the energy with respect to the rotor angle
        d_W = -eps * n * np.imag(exp_j_theta_m**n) * np.abs(psi_r - psi_s) ** 2
        return i_s, i_r, 1.5 * (np.imag(i_s * np.conj(psi_s)) - d_W / (2 * L_ell))

    par = model.SpatialSaturatedInductionMachinePars(
        n_p=2, R_s=R_s, R_r=R_r, magnetic_map_fcn=magnetic_map
    )
    machine = model.InductionMachine(par)
    set_im_operating_point(machine, w_M)
    inp, out = machine.inp, machine.out
    p_s = 1.5 * np.real(inp.u_s_ab * np.conj(out.i_s_ab))
    p_loss = 1.5 * (R_s * abs(out.i_s_ab) ** 2 + R_r * abs(out.i_r_dq) ** 2)
    h = 1e-6
    state, d_state = np.array(machine.get_states()), np.array(machine.rhs(0.0))
    psi_s, psi_r, theta_m = state + h * d_state
    W_p = energy(psi_s, psi_r, theta_m.real)
    psi_s, psi_r, theta_m = state - h * d_state
    W_n = energy(psi_s, psi_r, theta_m.real)
    p_field = 1.5 * (W_p - W_n) / (2 * h)
    assert p_s - p_loss - out.tau_M * inp.w_M == pytest.approx(p_field, rel=1e-6)
    assert_ac_port(machine)


@pytest.mark.parametrize("w_M", [-120.0, 0.0, 50.0])
def test_sm_ac_port(w_M: float) -> None:
    """
    The AC port of a synchronous machine gives the stator current derivative.

    The derivative equals the analytic one for an anisotropic magnetic map that depends
    on the rotor angle, also at standstill and in the reverse direction. The map is
    synthetic: a spatial harmonic modulates the inverse inductances of the 2.2-kW IPMSM
    used in the other tests.

    """
    n_p, R_s, L_d, L_q, psi_f, eps, n = 3, 3.6, 0.036, 0.051, 0.545, 0.1, 6

    def current(psi_s: Any) -> Any:
        """Current map without the spatial harmonic."""
        return (np.real(psi_s) - psi_f) / L_d + 1j * np.imag(psi_s) / L_q

    def magnetic_map(psi_s: Any, exp_j_theta_m: Any) -> tuple[Any, Any]:
        k = 1 + eps * np.real(exp_j_theta_m**n)
        i_0 = current(psi_s)
        i_s = k * i_0
        # Torque from the energy k*W_0, where W_0 is the energy without the harmonic
        W_0 = 0.5 * (L_d * np.real(i_0) ** 2 + L_q * np.imag(i_0) ** 2)
        d_W = -eps * n * np.imag(exp_j_theta_m**n) * W_0
        return i_s, 1.5 * (np.imag(i_s * np.conj(psi_s)) - d_W)

    par = model.SpatialSaturatedSynchronousMachinePars(
        n_p=n_p, R_s=R_s, magnetic_map_fcn=magnetic_map
    )
    machine = model.SynchronousMachine(par)
    psi_s, theta_m, u_s_ab = 0.6 + 0.3j, 0.4, 170 - 80j
    machine.state.psi_s_dq, machine.state.theta_m = psi_s, theta_m
    machine.inp.u_s_ab, machine.inp.w_M = u_s_ab, w_M
    machine.set_outputs(0.0)
    port = machine.compute_ac_port()

    # Analytic derivative of the stator current in stator coordinates
    w_m, exp_j_theta_m = n_p * w_M, np.exp(1j * theta_m)
    k, d_k = 1 + eps * np.cos(n * theta_m), -eps * n * np.sin(n * theta_m)
    i_0 = current(psi_s)
    i_s = k * i_0
    d_psi_s = u_s_ab / exp_j_theta_m - R_s * i_s - 1j * w_m * psi_s
    d_i_s = k * (d_psi_s.real / L_d + 1j * d_psi_s.imag / L_q) + d_k * w_m * i_0
    d_i_s_ab = exp_j_theta_m * (d_i_s + 1j * w_m * i_s)
    u = u_s_ab - port.e
    assert port.i == pytest.approx(exp_j_theta_m * i_s)
    assert complex(*(port.Y @ [u.real, u.imag])) == pytest.approx(d_i_s_ab, rel=1e-6)
