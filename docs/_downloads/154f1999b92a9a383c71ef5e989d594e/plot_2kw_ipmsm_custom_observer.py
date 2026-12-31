"""
2.2-kW IPMSM, custom observer
=============================

This example shows how to simulate your own observer without changing *motulator*. A
sensorless observer based on the active flux [#Bol2008]_ is implemented for flux-vector
control of a 2.2-kW interior permanent-magnet synchronous machine (IPMSM).

"""

# %%
from cmath import exp, phase
from math import pi

import matplotlib.pyplot as plt

import motulator.drive.control.sm as control
from motulator.drive import model, utils

nom = utils.NominalValues(U=370, I=4.3, f=75, P=2.2e3, tau=14)
base = utils.BaseValues.from_nominal(nom, n_p=3)

# %%
# Define the observer, whose interface is :class:`motulator.drive.control.sm.Observer`.
# At every sampling instant, the controller calls the methods `compute_output` and
# `update`. The outputs are saved to the results. To save other signals, extend
# :class:`motulator.drive.control.sm.ObserverOutputs` with new fields.
#
# The stator flux linkage is estimated in stator coordinates using the voltage model,
# which is corrected by the current model. A phase-locked loop tracks the angle of the
# active flux `psi_s - L_q*i_s`, which is parallel to the d axis of the rotor. For
# simplicity, the flux correction is proportional, and the speed estimate is taken from
# the integrator of the phase-locked loop.


class ActiveFluxObserver:
    """
    Sensorless observer based on the active flux.

    Parameters
    ----------
    par : SynchronousMachinePars
        Machine parameters.
    k_o : float, optional
        Flux estimation gain (1/s), defaults to 2*pi*5.
    alpha_o : float, optional
        Speed estimation poles (rad/s), defaults to 2*pi*100.

    """

    sensorless = True  # The rotor speed and angle are estimated

    def __init__(
        self,
        par: model.SynchronousMachinePars,
        k_o: float = 2 * pi * 5,
        alpha_o: float = 2 * pi * 100,
    ) -> None:
        self.par = par
        self.k_o = k_o
        self.alpha_o = alpha_o
        # States
        self.psi_s_ab = complex(par.psi_f)  # Stator flux linkage
        self.w_M = 0.0  # Mechanical rotor speed
        self.theta_m = 0.0  # Electrical rotor angle

    def compute_output(
        self, u_s_ab: complex | None, meas: control.Measurements
    ) -> control.ObserverOutputs:
        """Compute the feedback signals in estimated rotor coordinates."""
        par, theta_m = self.par, self.theta_m
        w_m = par.n_p * self.w_M
        i_s = exp(-1j * theta_m) * meas.i_s_ab
        psi_s_dq = complex(par.psi_s_dq(i_s))  # Current model
        if u_s_ab is None:  # Gates blocked
            psi_s = psi_s_dq
            u_s_zoh = par.R_s * i_s + 1j * w_m * psi_s
        else:
            psi_s = exp(-1j * theta_m) * self.psi_s_ab
            u_s_zoh = exp(-1j * theta_m) * u_s_ab
        eps = phase(psi_s - par.L_q * i_s) / par.n_p  # Angle of the active flux
        return control.ObserverOutputs(
            i_s=i_s,
            u_s_zoh=u_s_zoh,
            psi_s=psi_s,
            tau_M=1.5 * par.n_p * (i_s * psi_s.conjugate()).imag,
            w_c=w_m + 2 * self.alpha_o * par.n_p * eps,
            w_m=w_m,
            w_M=self.w_M,
            theta_c=theta_m,
            theta_m=theta_m,
            u_dc=meas.u_dc,
            psi_f=par.psi_f,
            e_o=psi_s_dq - psi_s,
            eps=eps,
        )

    def update(self, T_s: float, out: control.ObserverOutputs) -> None:
        """Update the states."""
        d_psi_s = out.u_s_zoh - self.par.R_s * out.i_s + self.k_o * out.e_o
        self.psi_s_ab = exp(1j * out.theta_m) * (out.psi_s + T_s * d_psi_s)
        self.w_M += T_s * self.alpha_o**2 * out.eps
        self.theta_m = (out.theta_m + T_s * out.w_c) % (2 * pi)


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
observer = ActiveFluxObserver(est_par)
vector_ctrl = control.FluxVectorController(est_par, reference_gen, observer=observer)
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

# %%
# .. rubric:: References
#
# .. [#Bol2008] Boldea, Paicu, Andreescu, "Active flux concept for motion-sensorless
#    unified AC drives," IEEE Trans. Power Electron., 2008,
#    https://doi.org/10.1109/TPEL.2008.2002394
