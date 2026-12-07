"""
5.6-kW IM, standstill identification with leakage saturation, FVC
=================================================================

This example simulates the standstill identification [#Mol2021]_ of a 5.6-kW induction
machine (IM), whose model includes the deep-bar effect, the saturation of the main flux
and of the leakage flux, and their cross-saturation. The voltage error of the converter
is identified first and compensated for in the other tests and in the control. After
the flux-integration tests [#Ert2019]_, a frequency sweep of sinusoidal steps on a DC
bias identifies the cage impedance, and an amplitude sweep shows how the leakage
inductance decreases as the current increases. The identified model is used in
sensorless flux-vector control (FVC).

"""

# %%
from math import pi

import numpy as np

import motulator.drive.control.im as control
from motulator.drive import commissioning, model, utils

# %%
# Compute base values based on the nominal values. The nominal speed is 1770 r/min.

nom = utils.NominalValues(U=460, I=9.5, f=60, P=5.6e3, tau=5.6e3 / (2 * pi * 1770 / 60))
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Configure the system model. The stator inductance of the Γ model saturates as a
# function of the stator flux linkage magnitude. The leakage inductance saturates as a
# function of the leakage flux linkage magnitude and, due to the cross-saturation, of
# the stator flux linkage magnitude. Its parameters are fitted to the leakage
# inductances identified in Fig. 11(a) of [#Mol2021]_, and the other machine parameters
# are taken from the same paper. The cage impedance is a ladder circuit of the first
# order. The converter has a dead time, and its power semiconductor devices have a
# threshold voltage. The phase current charges the output capacitance of the converter
# leg during the dead time, which reduces the voltage error at low currents [#Bed2015]_.
# The threshold current of this effect is chosen as 0.03 p.u. for this simulation. The
# voltage error caused by the dead time is proportional to the switching frequency, so
# the tests and the control use the same sampling period. At high currents, the actual
# voltage error is the threshold voltage plus the DC-bus voltage times the ratio of the
# dead time to the carrier period, which is two sampling periods.

L_s = utils.StatorInductance(L_su=0.1857, c=1.4, S=6)
L_ell_u, L_ell_inf, psi_ell_c, psi_s_c = 98.4e-3, 9.03e-3, 24.8e-3, 0.628


def leakage_inductance(psi_s, psi_ell):
    """Chord leakage inductance (H) at the flux linkage magnitudes (Vs)."""
    b = np.sqrt(1 + (psi_s / psi_s_c) ** 2 + (psi_ell / psi_ell_c) ** 2)
    return 1 / (1 / L_ell_inf - (1 / L_ell_inf - 1 / L_ell_u) / b)


def current_map(psi_s, psi_r):
    """
    Stator and rotor currents (A) as functions of the flux linkages (Vs).

    The currents are the gradients of the energy function::

        W = W_s(abs(psi_s)) + abs(psi_ell)**2/(2*L_ell_inf)
            - (1/L_ell_inf - 1/L_ell_u)*psi_ell_c**2*(b - a)

    where the gradient of `W_s` is ``psi_s/L_s(abs(psi_s))``, ``psi_ell = psi_r -
    psi_s``, ``a = sqrt(1 + abs(psi_s/psi_s_c)**2)``, and ``b = sqrt(a**2 +
    abs(psi_ell/psi_ell_c)**2)``. Hence, the magnetic model is lossless.

    """
    psi_ell = psi_r - psi_s
    i_r = psi_ell / leakage_inductance(np.abs(psi_s), np.abs(psi_ell))
    a = np.sqrt(1 + np.abs(psi_s / psi_s_c) ** 2)
    b = np.sqrt(a**2 + np.abs(psi_ell / psi_ell_c) ** 2)
    k = (1 / L_ell_inf - 1 / L_ell_u) * (psi_ell_c / psi_s_c) ** 2
    i_x = k * (1 / a - 1 / b) * psi_s  # Due to the cross-saturation
    return psi_s / L_s(np.abs(psi_s)) + i_x - i_r, i_r


cage = model.CageImpedance(R=[0.64, 2.1], L=[3.6e-3])
par = model.SaturatedInductionMachinePars(
    n_p=2, R_s=0.93, R_r=cage, current_map_fcn=current_map
)
u_dc = 540  # DC-bus voltage (V)
t_d = 2e-6  # Dead time (s)
u_th = 1.0  # Threshold voltage (V)
T_s = 250e-6  # Sampling period (s) of the control system
err_act = commissioning.ConverterVoltageError(
    u_delta=u_th + u_dc * t_d / (2 * T_s), sign=utils.SmoothSign(0.03 * base.i)
)


def create_model() -> model.Drive:
    """Create the system model."""
    converter = model.VoltageSourceConverter(
        u_dc=u_dc, modulator=model.ZOH(t_d=t_d), u_th=u_th, sign=err_act.sign
    )
    return model.Drive(
        model.InductionMachine(par), model.MechanicalSystem(J=0.1), converter
    )


# %%
# Identify the voltage error of the converter. The tests are run along the β axis, so
# that two phases carry the same current in opposite directions and the third phase
# carries no current [#Bia2021]_. The DC current is increased in steps of 2 s, which is
# about seven rotor time constants, so that the voltage of a phase settles to the
# resistive voltage drop plus the voltage error. The stator resistance and the voltage
# error are fitted to these DC voltages [#Bed2015]_. The current controller is tuned
# using a rough estimate of the leakage inductance. The figure shows the component of
# the voltage error along the axis of the tests, which approaches 2/√3 times the voltage
# error of a phase at high currents.

steps = [
    commissioning.CurrentStep(i_s * base.i, 2)
    for i_s in (0.02, 0.05, 0.1, 0.2, 0.5, 1.0)
]
test_ctrl = commissioning.SingleAxisTestController(
    steps, L=0.2 * base.L, T_s=T_s, theta=pi / 2
)
ctrl = commissioning.StandstillTestControlSystem(test_ctrl)
res = model.Simulation(create_model(), ctrl).simulate(t_stop=test_ctrl.duration)
dc = commissioning.get_dc_step_data(res.ctrl)
R_s, err = commissioning.fit_converter_voltage_error(dc.i_s, dc.u_s)
print(f"R_s: {R_s:.3f} Ω (actual {par.R_s})")
print(f"u_delta: {err.u_delta:.2f} V (actual {err_act.u_delta:.2f} V)")
print(f"i_th: {err.sign.i_th / base.i:.3f} p.u. (actual 0.03 p.u.)")
commissioning.plot_converter_voltage_error(dc, R_s, err, base, err_act=err_act)

# %%
# Simulate the other tests, in which the voltage error of the converter is compensated
# for. Each flux-integration test is a current step from zero, lasting twice the
# integration time of 2 s. The tests are run with both current directions. Then,
# sinusoidal voltages are superimposed on the DC bias of 0.4 p.u. In the frequency
# sweep, their amplitude is proportional to the frequency, so that the current amplitude
# is small and approximately constant. In the amplitude sweep at 50 Hz, the amplitude
# increases until the amplitude of the rotor current is close to the nominal current.

tau = 2.0
steps = [
    commissioning.CurrentStep(i, 2 * tau)
    for i_s in (0.15, 0.3, 0.5, 0.75, 1.0)
    for i in (i_s * base.i, 0, -i_s * base.i, 0)
]
steps += [commissioning.CurrentStep(0.4 * base.i, 2 * tau)]
frequency_sweep = [
    commissioning.SinusoidalStep(f, 0.008 * base.psi * 2 * pi * f)
    for f in (10, 20, 40, 50, 80, 100)
]
amplitude_sweep = [
    commissioning.SinusoidalStep(50, k * base.psi * 2 * pi * 50)
    for k in (0.05, 0.1, 0.2)
]
steps += frequency_sweep + amplitude_sweep
test_ctrl = commissioning.SingleAxisTestController(steps, L=0.2 * base.L, T_s=T_s)
ctrl = commissioning.StandstillTestControlSystem(test_ctrl, control.PWM(d_err=err))
res = model.Simulation(create_model(), ctrl).simulate(t_stop=test_ctrl.duration)
commissioning.plot_single_axis_tests(res, base)

# %%
# Fit the saturable stator inductance to the results of the flux-integration tests.

data = commissioning.get_flux_integration_data(res.ctrl)
L_s_fit = commissioning.fit_stator_inductance(data.i_s, data.psi_s)
print(f"L_su: {1e3 * L_s_fit.L_su:.1f} mH (actual {1e3 * L_s.L_su:.1f} mH)")
print(f"c: {L_s_fit.c:.3f} Vs (actual {L_s.c}), S: {L_s_fit.S} (actual {L_s.S})")
commissioning.plot_stator_inductance(data, L_s_fit, base, L_s_act=L_s)

# %%
# Fit the cage impedance and the leakage inductance to the rotor-branch impedances of
# the frequency sweep. The fitted leakage inductance is the incremental one at the DC
# bias.

imp = commissioning.get_impedance_data(res.ctrl)
n = len(frequency_sweep)  # The steps of the frequency sweep come first
f, Z_0 = imp.f[:n], commissioning.rotor_branch_impedance(imp, R_s, L_s_fit)[:n]
cage_fit, L_ell_0 = commissioning.fit_rotor_impedance(f, Z_0)
psi_s_0 = L_s.flux(0.4 * base.i)  # Actual stator flux linkage at the DC bias
L_ell_0_act = leakage_inductance(psi_s_0, 0)
print(f"R_r: {cage_fit.R[0]:.3f} Ω (actual {cage.R[0]})")
print(f"R_r1: {cage_fit.R[1]:.2f} Ω (actual {cage.R[1]})")
print(f"L_r: {1e3 * cage_fit.L[0]:.2f} mH (actual {1e3 * cage.L[0]})")
print(f"L_ell_0: {1e3 * L_ell_0:.2f} mH (actual {1e3 * L_ell_0_act:.2f} mH)")
commissioning.plot_rotor_impedance(
    f, Z_0, cage_fit, L_ell_0, base, cage_act=cage, L_ell_act=L_ell_0_act
)

# %%
# Compute the leakage inductance of each sinusoidal step from its rotor-branch
# impedance by subtracting the impedance of the fitted cage [#Mol2020]_. The result is
# the equivalent inductance of the fundamental component at the amplitude of the rotor
# current. The control uses the leakage inductance of the step whose rotor current
# amplitude is closest to the nominal current. The actual chord inductance, i.e., the
# ratio of the leakage flux linkage to the rotor current, is plotted at the stator flux
# linkage of the DC bias. The tests give slightly higher values, since the current of a
# sinusoidal step is lower than its amplitude for most of the period, where the leakage
# inductance is higher.

leak = commissioning.get_leakage_data(imp, R_s, L_s_fit, cage_fit)
k = np.argmin(np.abs(leak.i_r - base.i))  # Step closest to the nominal current
L_ell = leak.L_ell[k]
print(f"L_ell: {1e3 * L_ell:.2f} mH at {leak.i_r[k] / base.i:.2f} p.u. rotor current")
commissioning.plot_leakage_inductance(
    leak, base, L_ell_act=lambda psi: leakage_inductance(psi_s_0, psi)
)

# %%
# Simulate sensorless FVC using the identified model with the leakage inductance close
# to the nominal current. With the higher incremental leakage inductance, the speed
# estimate would oscillate. The voltage error of the converter is compensated for as
# in the tests.

est_par = model.InductionMachinePars(
    n_p=2, R_s=R_s, R_r=cage_fit, L_ell=L_ell, L_s=L_s_fit
)
cfg = control.FluxVectorControllerCfg(psi_s_nom=base.psi, i_s_max=1.5 * base.i, T_s=T_s)
vector_ctrl = control.FluxVectorController(est_par, cfg)
speed_ctrl = control.SpeedController(J=0.1, alpha_s=2 * pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl, control.PWM(d_err=err))
ctrl.set_speed_ref(lambda t: (t > 0.2) * 0.5 * base.w_M)
mdl = create_model()
mdl.mechanics.set_external_load_torque(lambda t: (t > 1) * nom.tau)
res = model.Simulation(mdl, ctrl).simulate(t_stop=1.6)
utils.plot(res, base)

# %%
# .. rubric:: References
#
# .. [#Bed2015] Bedetti, Calligaro, Petrella, "Self-commissioning of inverter dead-time
#    compensation by multiple linear regression based on a physical model," IEEE Trans.
#    Ind. Appl., 2015, https://doi.org/10.1109/TIA.2015.2436882
#
# .. [#Bia2021] Biason, Calligaro, Iurich, Petrella, Shahdadi, "Advances on analysis,
#    modeling and accurate self-commissioning compensation of inverter dead-time
#    distortion based on a physical model," Proc. IEEE ECCE, 2021,
#    https://doi.org/10.1109/ECCE47101.2021.9594922
#
# .. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill
#    identification of an induction motor model including deep-bar and saturation
#    characteristics," IEEE Trans. Ind. Appl., 2021,
#    https://doi.org/10.1109/TIA.2021.3089458
#
# .. [#Mol2020] Mölsä, Saarakkala, Hinkkanen, Arkkio, Routimo, "A dynamic model for
#    saturated induction machines with closed rotor slots and deep bars," IEEE Trans.
#    Energy Convers., 2020, https://doi.org/10.1109/TEC.2019.2950810
#
# .. [#Ert2019] Erturk, Akin, "A robust method for induction motor magnetizing curve
#    identification at standstill," IEEE Access, 2019,
#    https://doi.org/10.1109/ACCESS.2019.2912769
