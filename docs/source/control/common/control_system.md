# Control System Framework

## Main Control Loop

The base class {class}`motulator.common.control.ControlSystem` implements the main control loop of discrete-time control systems, which has the following steps:

1. Sample the measurement signals `meas` from the sensors of the continuous-time system model `mdl`, see {class}`motulator.common.model.Sensor`.
1. Get the feedback signals `fbk` from the measurements and, if any, from an observer or a phase-locked loop.
1. Compute the reference signals `ref` based on the feedback signals `fbk`.
1. Save the feedback signals `fbk` and the reference signals `ref` so they can be accessed after the simulation.
1. Update the states of the control system for the next sampling instant.
1. Return the sampling period `T_s` and the duty ratios `d_abc` for the modulator of the converter.

## Vector Controllers

The vector controllers of drives and grid converters take their parts as arguments. The interface of each part is given in parentheses:

- The observer, or the phase-locked loop, gives the feedback signals ({class}`~motulator.drive.control.sm.Observer`).
- The reference generator computes the flux and torque references ({class}`~motulator.drive.control.sm.BaseFluxReferenceGenerator`) or the current reference ({class}`~motulator.drive.control.sm.BaseCurrentReferenceGenerator`).
- The control law, i.e., the flux and torque controller or the current controller, computes the voltage reference ({class}`~motulator.common.control.ControlLaw`).

For grid converters, the interfaces are {class}`motulator.grid.control.Observer` and {class}`motulator.grid.control.BaseCurrentReferenceGenerator`. In {class}`motulator.grid.control.ObserverBasedGridController`, the parts are the observer and the reference generator ({class}`motulator.grid.control.GridReferenceGenerator`), and the control law is included in the controller. Each part has its own settings. You can also use your own part, which needs only the methods and attributes of the interface, see the examples in {doc}`/drive_examples/extending/index`.

## Gate Enable

The control system can block the gates of the converter with `set_enable`, constantly or as a function of time. While the gates are blocked, the reference signals are computed by `compute_standby_output` instead of `compute_output`, so that the observers or the phase-locked loop keep running, and the speed and DC-bus voltage controllers are not updated. The drive and grid converter control systems support this, except the power-synchronization control ({class}`motulator.grid.control.PowerSynchronizationController`) and the standstill tests ({class}`motulator.drive.commissioning.StandstillTestControlSystem`). After the release, a sensorless synchronous machine drive catches the rotating machine with a flying start, while a sensorless induction machine drive needs a speed search, which is not included in this package, if the speed has changed. The model of the converter with blocked gates is described in {doc}`/model/common/converters`.

## Data Flow and Storage

[Figure 1](fig:overall_system) illustrates the structure and data flow in a typical simulation model. [Figure 2](fig:discrete_control_system) exemplifies an internal structure of a typical control system. The text in italics refers to the default object names used in the software.

In discrete-time control systems, the signals are collected into these key objects during the simulation:

`meas`
: Contains raw measured signals from sensors (e.g., `meas.u_dc` for measured DC-bus voltage).

`fbk`
: Contains signals used by controllers, including both measured quantities (`fbk.u_dc`) and estimated values (such as `fbk.psi_s` for stator flux linkage). The `fbk` object is saved at each controller time step.

`ref`
: Contains reference signals, both external references (such as `ref.w_M` for speed reference) and internally generated control outputs (such as `ref.d_abc` for converter duty ratios). The `ref` object is saved at each controller time step.

The inputs, states, and outputs of the subsystems of the system model are saved at the solution points of the solver.

```{figure} ../figs/overall_system.svg
---
name: fig:overall_system
class: invert-colors-dark
width: 100%
align: center
alt: Block diagram of the control system
---
*Figure 1:* Block diagram illustrating the structure and data flow in a typical simulation model. The lower part of the figure illustrates how the data is saved. The post-processing is automatically done after the simulation.
```

```{figure} ../figs/discrete_control_system.svg
---
name: fig:discrete_control_system
class: invert-colors-dark
width: 100%
align: center
alt: Block diagram of the discrete control system
---
*Figure 2:* Block diagram exemplifying the internal structure of a typical cascade control system. The observer is optional, or it can be, e.g., a phase-locked loop.
```

## Accessing the Data

Time series of simulation results are available as NumPy arrays in the {class}`motulator.common.model.SimulationResults` object, named `res` in the following:

- Feedback signals: `res.ctrl.fbk`
- Reference signals: `res.ctrl.ref`
- System model signals: `res.mdl`

The complex signals of `fbk` and `ref` are space vectors in the coordinates of the control system, except the signals in stationary coordinates, whose names end in `_ab`. A new field in `fbk` or `ref` is saved and becomes available in the results automatically.

The {doc}`/drive_examples/index` and {doc}`/grid_examples/index` example scripts demonstrate how to access and visualize the data.
