"""
5.6-kW saturated PM-SyRM, FVC
=============================

This example simulates sensorless flux-vector control (FVC) of a 5.6-kW permanent-magnet
synchronous reluctance machine (PM-SyRM, Baldor ECS101M0H7EF4) drive. The machine model
is parametrized using the flux map data, measured using the constant-speed test.

The control system is parametrized using an algebraic saturation model from [#Lel2024]_,
fitted to the measured data. For comparison, the measured data is plotted together with
the model predictions.

This example also demonstrates the mechanical-model-based speed observer [#Lor1991]_,
which avoids the lag of the speed estimate in accelerations. This is particularly useful
for PM-SyRMs, whose comparatively large q-axis inductance otherwise limits the
speed-estimation bandwidth.

"""
# %%

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

import motulator.drive.control.sm as control
from motulator.drive import model, utils

nom = utils.NominalValues(U=460, I=8.8, f=60, P=5.6e3, tau=29.7)
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Load and plot the measured flux map data, which parametrizes the machine model.

p = Path(__file__).resolve().parent if "__file__" in globals() else Path.cwd()
meas_data = np.load(p.parent / "data" / "baldor_400rpm_map.npz")
i_s_dq_map = meas_data["i_s_dq"]
psi_s_dq_map = meas_data["psi_s_dq"]

meas_flux_map = utils.MagneticModel(
    i_s_dq=i_s_dq_map, psi_s_dq=psi_s_dq_map, type="flux_map"
)

# sphinx_gallery_thumbnail_number = 4
utils.plot_flux_vs_current(meas_flux_map, base, x_lims=(-1.5, 1.5))
plt.show()

# %%
# Create a saturation model, which will be used in the control system.

est_current_map = utils.SaturationModelPMSyRM(
    a_d0=3.96,
    a_dd=28.5,
    S=4,
    a_q0=5.89,
    a_qq=2.67,
    T=6,
    a_dq=41.5,
    U=1,
    V=1,
    a_b=81.75,
    a_bp=1,
    k_q=0.1,
    psi_n=0.804,
    W=2,
)

# %%
# Compare the saturation model with the measured data.

est_current_map = est_current_map.as_magnetic_model(
    d_range=np.linspace(-0.1 * base.psi, base.psi, 256),
    q_range=np.linspace(-1.4 * base.psi, 1.4 * base.psi, 256),
)
est_flux_map = est_current_map.invert()

# Plot the saturation model (surface) and the measured data (points), with the
# constant-current loci at the measured currents
current_loci = (i_s_dq_map[:, 0].real / base.i, i_s_dq_map[0, :].imag / base.i)
utils.plot_map(
    est_flux_map,
    "d",
    base,
    lims={"x": (-2, 2), "y": (-2, 2), "z": (0, 1)},
    ticks={"x": [-2, -1, 0, 1, 2], "y": [-2, -1, 0, 1, 2]},
    raw_data=meas_flux_map,
    current_loci=current_loci,
)
utils.plot_map(
    est_flux_map,
    "q",
    base,
    lims={"x": (-2, 2), "y": (-2, 2), "z": (-1.5, 1.5)},
    ticks={"x": [-2, -1, 0, 1, 2], "y": [-2, -1, 0, 1, 2]},
    raw_data=meas_flux_map,
    current_loci=current_loci,
)
plt.show()

# %%
# Configure the system model.

meas_curr_map = meas_flux_map.invert()
par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=0.63, i_s_dq_fcn=meas_curr_map)
machine = model.SynchronousMachine(par)
mechanics = model.MechanicalSystem(J=0.05)
converter = model.VoltageSourceConverter(u_dc=540)
mdl = model.Drive(machine, mechanics, converter)

# %%
# Configure the control system. Since the inertia estimate `J` is given, the
# mechanical-model-based speed observer is used, and its load-torque estimate provides
# the integral action (`alpha_i = 0`). The factor `c_q = 0.95` gives a margin against an
# overestimated q-axis inductance, see :ref:`sm_obs_margin`.

est_par = control.SaturatedSynchronousMachinePars(
    n_p=2, R_s=0.63, psi_s_dq_fcn=est_flux_map
)
reference_gen = control.ReferenceGenerator(est_par, i_s_max=2 * base.i)
flux_torque_ctrl = control.FluxTorqueController(est_par, alpha_i=0)
observer = control.SpeedFluxObserver(est_par, alpha_o=2 * np.pi * 8, c_q=0.95, J=0.05)
vector_ctrl = control.FluxVectorController(
    est_par, reference_gen, flux_torque_ctrl=flux_torque_ctrl, observer=observer
)
speed_ctrl = control.SpeedController(J=0.05, alpha_s=2 * np.pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)

# %%
# Plot the control loci.

i_s_vals = [1, 2, 3]  # Current values for the plots
mc = utils.MachineCharacteristics(est_par, i_s_vals, base)
mc.plot_flux_vs_torque()
mc.plot_current_vs_torque()
mc.plot_current_loci()
mc.plot_flux_loci()
plt.show()

# %%
# Set the speed reference and the external load torque.

ctrl.set_speed_ref(lambda t: (t > 0.2) * 2 * base.w_M)
mdl.mechanics.set_external_load_torque(lambda t: (t > 1.25) * 0.7 * nom.tau)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=2)
utils.plot(res, base)
plt.show()

# %%
# .. rubric:: References
#
# .. [#Lel2024] Lelli, Hinkkanen, Giulii Capponi, "A saturation model based on a
#    simplified equivalent magnetic circuit for permanent magnet machines," Proc. ICEM,
#    2024, https://doi.org/10.1109/ICEM60801.2024.10700403
#
# .. [#Lor1991] Lorenz, Van Patten, "High-resolution velocity estimation for
#    all-digital, AC servo drives," IEEE Trans. Ind. Appl., 1991,
#    https://doi.org/10.1109/28.85485
