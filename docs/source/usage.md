# Usage

After {doc}`installation`, *motulator* can be used by creating a continuous-time system model, a discrete-time control system, and a simulation object.

## Quick Start

```{include} ../../README.md
---
start-after: '## Quick start'
end-before: '## From simulation to the laboratory'
---
```

## Settings of the Quick Start

The quick start uses the following settings. Each code block replaces the corresponding lines of the quick start.

### Sensorless Control

By default, the observer of the controller estimates the rotor speed and angle. For sensored control, add a sensor to the system model and select the sensored mode of the observer. A synchronous machine needs the angle sensor `theta_M` and an induction machine the speed sensor `w_M`.

```python
mdl = model.Drive(
    model.SynchronousMachine(par),
    model.MechanicalSystem(J=0.015),
    model.VoltageSourceConverter(u_dc=540),
    sensors=model.DriveSensors(theta_M=model.Sensor()),
)
observer = control.SpeedFluxObserver(par, sensorless=False)
vector_ctrl = control.FluxVectorController(par, reference_gen, observer=observer)
```

### Averaged Converter Voltage

By default, the converter produces the average voltage over each sampling period. To see the switching ripple, select the carrier comparison as the modulator of the converter.

```python
model.VoltageSourceConverter(u_dc=540, modulator=model.CarrierComparison())
```

### Accurate Parameter Estimates

The quick start gives the controller the parameters of the system model, so the parameter estimates are accurate. To study parameter errors, give the controller another parameter object.

```python
est_par = control.SynchronousMachinePars(
    n_p=3, R_s=0.9 * 3.6, L_d=0.036, L_q=0.051, psi_f=0.545
)
reference_gen = control.ReferenceGenerator(est_par, i_s_max=6.5)
vector_ctrl = control.FluxVectorController(est_par, reference_gen)
```

## Simulation Results

The {class}`motulator.common.model.SimulationResults` object returned by the simulation has the signals of the system model in `res.mdl` and those of the control system in `res.ctrl`, see {doc}`/control/common/control_system`.

```python
print(res.success)  # False if the simulation failed numerically
print(res.mdl.mechanics.w_M[-1])  # Rotor speed at the end (rad/s)
print(res.ctrl.fbk.w_M[-1])  # Its estimate in the control system
```

- `res.mdl` has the continuous-time signals of the subsystems at the time instants `res.mdl.t`. Since these instants are unevenly spaced, compute the means and the harmonics of the signals with {func}`motulator.common.utils.harmonics`.
- `res.ctrl.ref` and `res.ctrl.fbk` have the references and the feedback signals at the sampling instants `res.ctrl.t`. The feedback signals include estimates, such as the speed in sensorless control, so evaluate the performance from `res.mdl`.

The plotting functions, such as {func}`motulator.drive.utils.plot` and {func}`motulator.grid.utils.plot_control_signals`, plot the main signals in SI units or, if base values are given, in per-unit values. They return their Matplotlib axes, which can be modified before the figures are shown with `plt.show()`, and they can plot on existing axes. The style for LaTeX documents is selected with {func}`motulator.common.utils.set_style`.

## Conventions

- Space vectors are peak-valued complex numbers, see {doc}`/model/common/space_vectors`. The suffix `_ab` marks stationary coordinates and `_dq` rotor coordinates, e.g., `i_s_ab` and `psi_s_dq`. Inside the controllers, the vectors are in the controller coordinates, and neither the coordinates nor the estimates are marked by a suffix.
- Reference values end in `_ref`, e.g., `tau_M_ref`.
- Lowercase `m` denotes electrical and uppercase `M` mechanical quantities, e.g., the electrical angular speed `w_m = n_p*w_M` and the mechanical angular speed `w_M`.
- SI units are used. The per-unit base values {class}`motulator.common.utils.BaseValues` are only used for plotting. The base torque differs from the rated torque.
- Current limits, such as `i_s_max`, are peak values, while the nameplate current and the line-to-line nameplate voltage are rms values. {class}`motulator.common.utils.NominalValues` takes the nameplate values, and `BaseValues.from_nominal` converts them to peak-valued base values. As an example, 1.5 times the rated current is `1.5*base.i`.
