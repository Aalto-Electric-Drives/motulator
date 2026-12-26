"""
2.2-kW IPMSM, custom current controller
=======================================

This example shows how to simulate your own controller without changing *motulator*. A
sensored PI current controller is implemented for a 2.2-kW interior permanent-magnet
synchronous machine (IPMSM).

"""

# %%
from cmath import exp
from dataclasses import dataclass
from math import pi

import motulator.drive.control.sm as control
from motulator.drive import model, utils

nom = utils.NominalValues(U=370, I=4.3, f=75, P=2.2e3, tau=14)
base = utils.BaseValues.from_nominal(nom, n_p=3)

# %%
# Define the feedback signals, which are saved at every sampling instant. To save other
# signals, add them as fields.


@dataclass
class Feedbacks:
    """Feedback signals in the controller coordinates."""

    i_s: complex  # Stator current
    psi_s: complex  # Stator flux linkage
    tau_M: float  # Electromagnetic torque
    w_M: float  # Mechanical angular speed
    w_c: float  # Angular speed of the coordinates
    theta_c: float  # Angle of the coordinates
    u_s_zoh: complex  # Stator voltage of the ongoing sampling period
    u_s: complex = 0j  # Stator voltage, set by the control system
    u_dc: float = 0.0  # DC-bus voltage, set by the control system


# %%
# Define the controller, whose interface is
# :class:`motulator.drive.control.sm.VectorController`. At every sampling instant, the
# control system calls the methods `get_feedback`, `compute_output`, and `update`. For
# simplicity, the d-axis current is controlled to zero.


class PICurrentController:
    """
    PI current controller with decoupling.

    Parameters
    ----------
    par : SynchronousMachinePars
        Machine parameters.
    i_s_max : float
        Maximum stator current (A).
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*200.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    sensorless = False  # The rotor speed and angle are measured
    k_comp = 1.5  # Delay compensation (sampling periods)

    def __init__(
        self,
        par: model.SynchronousMachinePars,
        i_s_max: float,
        alpha_c: float = 2 * pi * 200,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
        self.i_s_max = i_s_max
        self.alpha_c = alpha_c
        self.T_s = T_s
        self.k_tau = 1.5 * par.n_p * par.psi_f  # Torque constant
        self.u_i = 0j  # Integral state

    def get_feedback(
        self, u_c_ab: complex | None, meas: control.Measurements
    ) -> Feedbacks:
        """Transform the measured current to rotor coordinates."""
        if meas.w_M is None or meas.theta_M is None:
            raise ValueError("Speed and position sensors are needed")
        n_p = self.par.n_p
        w_c, theta_c = n_p * meas.w_M, n_p * meas.theta_M
        i_s = exp(-1j * theta_c) * meas.i_c_ab
        psi_s = complex(self.par.psi_s_dq(i_s))
        tau_M = 1.5 * n_p * (i_s * psi_s.conjugate()).imag
        if u_c_ab is None:  # Gates blocked
            u_s_zoh = 1j * w_c * psi_s
        else:
            u_s_zoh = exp(-1j * theta_c) * u_c_ab
        return Feedbacks(i_s, psi_s, tau_M, meas.w_M, w_c, theta_c, u_s_zoh)

    def compute_output(self, tau_M_ref: float, fbk: Feedbacks) -> control.References:
        """Compute the voltage reference from the torque reference."""
        i_q_ref = max(-self.i_s_max, min(tau_M_ref / self.k_tau, self.i_s_max))
        i_s_ref = 1j * i_q_ref
        psi_s_ref = complex(self.par.psi_s_dq(i_s_ref))
        u_s_ref = (
            self.alpha_c * (psi_s_ref - fbk.psi_s)  # Proportional action
            + self.u_i  # Integral action
            + 1j * fbk.w_c * fbk.psi_s  # Decoupling
        )
        tau_M_ref = self.k_tau * i_q_ref  # Limited torque reference
        return control.References(self.T_s, tau_M=tau_M_ref, u_s=u_s_ref, i_s=i_s_ref)

    def update(self, ref: control.References, fbk: Feedbacks) -> None:
        """Update the integral state, with anti-windup."""
        par, u_err = self.par, ref.u_s_lim - ref.u_s
        i_s_err = (u_err.real / par.L_d + 1j * u_err.imag / par.L_q) / self.alpha_c
        self.u_i += self.T_s * self.alpha_c * par.R_s * (ref.i_s + i_s_err - fbk.i_s)

    def post_process(self, ts) -> None:
        """No post-processing."""


# %%
# Configure the system model.

par = model.SynchronousMachinePars(n_p=3, R_s=3.6, L_d=0.036, L_q=0.051, psi_f=0.545)
machine = model.SynchronousMachine(par)
mechanics = model.MechanicalSystem(J=0.015)
converter = model.VoltageSourceConverter(u_dc=540)
sensors = model.DriveSensors(w_M=model.Sensor(), theta_M=model.Sensor())
mdl = model.Drive(machine, mechanics, converter, sensors=sensors)

# %%
# Configure the control system.

est_par = par  # Assume accurate model parameter estimates
current_ctrl = PICurrentController(est_par, i_s_max=1.5 * base.i)
speed_ctrl = control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
ctrl = control.VectorControlSystem(current_ctrl, speed_ctrl)

# %%
# Set the speed reference and the external load torque.

ctrl.set_speed_ref(lambda t: (t > 0.1) * 0.8 * base.w_M)
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.6) * 0.7 * nom.tau)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=1)
utils.plot(res, base)
