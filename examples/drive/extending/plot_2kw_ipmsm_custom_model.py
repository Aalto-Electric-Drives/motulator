"""
2.2-kW IPMSM, custom mechanical model
=====================================

This example shows how to simulate your own system model without changing *motulator*.
A 2.2-kW interior permanent-magnet synchronous machine (IPMSM) drives the drum of a
washing machine with unbalanced laundry. The drum model and its parameters are from
[#Mar2021]_.

"""

# %%
from dataclasses import dataclass, field
from math import pi

import numpy as np
from scipy.constants import g

import motulator.drive.control.sm as control
from motulator.common.model import Subsystem, SubsystemTimeSeries
from motulator.drive import model, utils

nom = utils.NominalValues(U=370, I=4.3, f=75, P=2.2e3, tau=14)
base = utils.BaseValues.from_nominal(nom, n_p=3)

# %%
# Define the inputs, outputs, and states. The drive model connects the signals by their
# names.


@dataclass
class Inputs:
    """Input signals."""

    tau_M: float = 0.0  # Electromagnetic torque (Nm)


@dataclass
class Outputs:
    """Output signals."""

    w_M: float = 0.0  # Rotor speed (rad/s)
    theta_M: float = 0.0  # Rotor angle (rad)


@dataclass
class States:
    """State variables."""

    w_M: complex = 0j
    theta_M: complex = 0j


# %%
# Define the time series of the results.


@dataclass
class UnbalancedDrumTimeSeries(SubsystemTimeSeries):
    """Time series of the drum."""

    w_M: np.ndarray
    theta_M: np.ndarray
    tau_L_tot: np.ndarray  # Total load torque
    tau_M: np.ndarray = field(init=False)  # Set by the drive model


# %%
# Define the model. The derivatives in `rhs` are in the order of the states.


class UnbalancedDrum(Subsystem):
    """
    Horizontal-axis drum with an unbalance.

    The rotor angle is zero when the unbalance is at its lowest position.

    Parameters
    ----------
    J : float
        Total moment of inertia (kgm²), including the unbalance.
    B : float
        Viscous friction coefficient (Nm/(rad/s)).
    m : float
        Mass of the unbalance (kg).
    r : float
        Drum radius (m).

    """

    angles = frozenset({"theta_M"})  # Angle states

    def __init__(self, J: float, B: float, m: float, r: float) -> None:
        self.inp = Inputs()
        self.out = Outputs()
        self.state = States()
        self.J = J
        self.B = B
        self.m = m
        self.r = r

    def load_torque(self, w_M, theta_M):
        """Total load torque (Nm) due to the friction and the gravity."""
        return self.B * w_M + self.m * g * self.r * np.sin(theta_M)

    def set_outputs(self, t: float) -> None:
        """Set the output signals."""
        self.out.w_M = self.state.w_M.real
        self.out.theta_M = self.state.theta_M.real

    def rhs(self, t: float) -> list[complex]:
        """Compute the state derivatives."""
        w_M, theta_M = self.state.w_M.real, self.state.theta_M.real
        d_w_M = (self.inp.tau_M - self.load_torque(w_M, theta_M)) / self.J
        return [d_w_M, w_M]

    def create_time_series(self, t: np.ndarray) -> UnbalancedDrumTimeSeries:
        """Create the time series from the saved states."""
        w_M = np.real(self._history["w_M"])
        theta_M = np.angle(np.exp(1j * np.real(self._history["theta_M"])))
        return UnbalancedDrumTimeSeries(w_M, theta_M, self.load_torque(w_M, theta_M))


# %%
# Configure the system model.

par = model.SynchronousMachinePars(n_p=3, R_s=3.6, L_d=0.036, L_q=0.051, psi_f=0.545)
machine = model.SynchronousMachine(par)
mechanics = UnbalancedDrum(J=0.2, B=0.075, m=0.75, r=0.2)
converter = model.VoltageSourceConverter(u_dc=540)
sensors = model.DriveSensors(w_M=model.Sensor(), theta_M=model.Sensor())
mdl = model.Drive(machine, mechanics, converter, sensors=sensors)

# %%
# Configure the control system.

est_par = par  # Assume accurate model parameter estimates
cfg = control.FluxVectorControllerCfg(i_s_max=1.5 * base.i, sensorless=False)
vector_ctrl = control.FluxVectorController(est_par, cfg)
speed_ctrl = control.SpeedController(J=0.2, alpha_s=2 * pi * 1)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)

# %%
# Set the speed reference to 100 r/min, simulate, and plot the results. The unbalance
# causes a speed ripple.

ctrl.set_speed_ref(lambda t: (t > 0.2) * 100 * 2 * pi / 60)
sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=2)
utils.plot(res, subplots=["speed", "torque", "current"])

# %%
# .. rubric:: References
#
# .. [#Mar2021] Martinello, Rubino, Bojoi, "An eDrive-based estimation method of the
#    laundry unbalance and laundry inertia for washing machine applications," Energies,
#    2021, https://doi.org/10.3390/en14030637
