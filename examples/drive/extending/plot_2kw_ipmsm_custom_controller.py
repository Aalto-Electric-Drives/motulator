"""
2.2-kW IPMSM, custom current controller
=======================================

This example shows how to simulate your own controller without changing *motulator*. A
PI current controller is implemented for current-vector control of a 2.2-kW interior
permanent-magnet synchronous machine (IPMSM).

"""

# %%
from math import pi

import matplotlib.pyplot as plt

import motulator.drive.control.sm as control
from motulator.drive import model, utils

nom = utils.NominalValues(U=370, I=4.3, f=75, P=2.2e3, tau=14)
base = utils.BaseValues.from_nominal(nom, n_p=3)

# %%
# Define the current controller, whose interface is
# :class:`motulator.drive.control.sm.ControlLaw`. At every sampling instant, the vector
# controller calls the methods `compute_output` and `update`. The argument `ref` has the
# references given by the reference generator, and `fbk` has the feedback signals given
# by the observer and the realized voltage `u_s`.


class PICurrentController:
    """
    PI current controller with decoupling.

    Parameters
    ----------
    par : SynchronousMachinePars
        Machine parameters.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*200.

    """

    k_comp = 1.5  # Angle-advance factor

    def __init__(
        self, par: model.SynchronousMachinePars, alpha_c: float = 2 * pi * 200
    ) -> None:
        self.par = par
        self.alpha_c = alpha_c
        self.u_i = 0j  # Integral state

    def compute_output(
        self, ref: control.References, fbk: control.ObserverOutputs
    ) -> complex:
        """Compute the voltage reference from the current reference."""
        psi_s_ref = complex(self.par.psi_s_dq(ref.i_s))
        psi_s = complex(self.par.psi_s_dq(fbk.i_s))
        return (
            self.alpha_c * (psi_s_ref - psi_s)  # Proportional action
            + self.u_i  # Integral action
            + 1j * fbk.w_m * psi_s  # Decoupling
        )

    def update(self, ref: control.References, fbk: control.ObserverOutputs) -> None:
        """Update the integral state, with anti-windup by the realized voltage."""
        par, u_err = self.par, fbk.u_s - ref.u_s
        i_s_err = (u_err.real / par.L_d + 1j * u_err.imag / par.L_q) / self.alpha_c
        self.u_i += ref.T_s * self.alpha_c * par.R_s * (ref.i_s + i_s_err - fbk.i_s)


# %%
# Configure the system model.

par = model.SynchronousMachinePars(n_p=3, R_s=3.6, L_d=0.036, L_q=0.051, psi_f=0.545)
machine = model.SynchronousMachine(par)
mechanics = model.MechanicalSystem(J=0.015)
converter = model.VoltageSourceConverter(u_dc=540)
mdl = model.Drive(machine, mechanics, converter)

# %%
# Configure the control system.

est_par = par  # Assume accurate model parameter estimates
reference_gen = control.ReferenceGenerator(est_par, i_s_max=1.5 * base.i)
current_ctrl = PICurrentController(est_par)
vector_ctrl = control.CurrentVectorController(
    est_par, reference_gen, current_ctrl=current_ctrl
)
speed_ctrl = control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)

# %%
# Set the speed reference and the external load torque.

ctrl.set_speed_ref(lambda t: (t > 0.2) * 2 * base.w_M)
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.8) * 0.7 * nom.tau)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=1.6)
utils.plot(res, base)
plt.show()
