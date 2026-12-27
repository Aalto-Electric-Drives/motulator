# AGENTS.md

This file provides guidance to AI coding agents working with code in this repository.

## Commands

Development uses a virtual environment in `.venv` (pyright is configured to use it). Install with `pip install -e .[dev,doc]`.

- Lint, format, and type check (the same checks as CI): `pre-commit run --all-files`
- Single file: `ruff check --fix <file>`, `ruff format <file>`, `pyright <file>`
- Build the docs (runs every example in `examples/`, slow): `make html` in `docs/`, or `sphinx-build -b html docs/source docs/build/html`
- Run one example: `python examples/drive/flux_vector/plot_2kw_ipmsm_fvc.py`
- Run the tests (about 3 min): `pytest`. A single test: `pytest tests/test_drive.py -k ipmsm_fvc_sensorless`

The tests in `tests/` run short closed-loop simulations and check physical properties of the response (e.g., speed tracking and torque balance) with loose tolerances, so they tolerate retuning of the controllers. The docstring examples in `motulator/` are run as doctests. The docs build additionally executes all examples, but it only checks that they run.

## Architecture

The package is split into `common` (shared base classes), `drive` (machine drives), and `grid` (grid converters). Each has `model/` (continuous-time system models), `control/` (discrete-time control algorithms), and `utils/`. Modules are private (`_name.py`), and the public API is re-exported through the `__init__.py` files. Drive controllers are grouped by machine type: `motulator.drive.control.sm` and `motulator.drive.control.im`.

### Simulation loop (`common/model/_simulation.py`)

`Simulation.simulate()` alternates between the control systems and the ODE solver:

1. Each control system is called at its own sampling instants (the first one at `mdl.t0`, or at `t_start` given to `Simulation`). The gate enable `ctrl.get_enable()`, evaluated once per sampling instant, blocks the gates before the call `ctrl(mdl, enabled)` and releases them after it, so that the measurements see the blocked converter. The call returns `(T_s, command)`, where the command is, e.g., the duty ratios `d_abc`, and the controller can change `T_s` at every step.
1. `converter.modulate(T_s, command)` converts the command into the gate states and their durations through `converter.modulator` (`ZOH` by default, or `CarrierComparison`), which also includes the computational delay.
1. `solve_ivp` integrates `mdl.rhs` between the sampling and switching instants of all the converters, with the switching states held constant. It restarts at the diode transitions of the blocked converters.

A `Model` has at most one converter, which a control system drives if it is a `ControlledConverter`. A `CompositeModel` combines several models sharing a `DCBus` (e.g., a `GridConverterSystem` with a diode bridge or an active front end, and a `Drive`). `Simulation` then takes a dict of control systems keyed by the names of the models with controlled converters, and the results are grouped by the model names (`res.mdl.drive`, `res.ctrl.drive`). The `DCBus` computes the DC currents of its converters from their inputs in `rhs()` instead of through the connections, since a converter output computed in `set_outputs()` would be one evaluation stale. It also reads the currents of its loads (`DCBus(..., loads=...)`), which the models add to their subsystems.

### System models (`common/model/_base.py`)

A `Model` (e.g., `drive.model.Drive`, `grid.model.GridConverterSystem`) is a dict of named subsystems, a `connections` dict mapping `(target_name, input_attr)` to `(source_name, output_attr)`, and an optional converter and `DCBus`. `Model.extend` adds subsystems and connections to an existing model, e.g., a sensor. Each subsystem has `inp`, `out`, and `state` dataclasses and implements `set_outputs(t)` and `rhs(t)`. The outputs are computed in the order of the direct dependencies declared in `feedthrough`, otherwise in the order of the subsystems. The fields of `state` define the solver's state vector in declaration order (numbers, or one-dimensional arrays for a variable number of states, real or complex depending on their values when the model is created), and the angle states listed in `angles` are wrapped into `[-pi, pi)`. All the fields of `inp`, `state`, and `out` are saved to the results under the subsystem names (`res.mdl.machine.i_s_ab`), and `post_process` can add derived signals. Measurements pass through `Sensor` subsystems. A control system samples them in `get_measurement` (`mdl.sensors.i_c.sample()`) and never reads the physical subsystems directly.

### Machine models (`drive/model/_machine.py`)

`SynchronousMachine` and `InductionMachine` are internally in rotor coordinates, with the electrical rotor angle as a state, and their interfaces are in stator coordinates. They read the machine from a parameter object through a protocol (`BaseSynchronousMachinePars`, `BaseInductionMachinePars` in `drive/utils/_parameters.py`). The controllers take their parameters through the protocols `BaseSynchronousMachineControlPars` (flux map `psi_s_dq`) and `BaseInductionMachineControlPars` (Γ-model parameters `gamma_pars()`, with the flux map `psi_s(i_s, psi_r)`). The parameter objects hold no controller state.

### Control systems (`common/control/_base.py`)

`ControlSystem.run_control_loop()` calls `get_measurement(mdl)` → `get_feedback(meas)` → `compute_output(fbk)` → `save(...)` → `update(ref, fbk)` → `get_command(ref)`. `ConverterControlSystem` holds the parts shared by the drive and grid control systems: the inner controller `inner_ctrl` (e.g., `FluxVectorController`, `ObserverBasedGridFormingController`), the PWM, and the external references. `PWM.get_realized_voltages` gives the realized voltages that the observers and the control laws use. The `ref` and `fbk` dataclasses are logged automatically at every step and turned into numpy arrays by `post_process()`, so a signal becomes available in the results by adding a field to them.

The inner controllers and their observers have the same interface in drives and grid converters. The control system calls `get_feedback(u_c_ab, meas)` of the inner controller, where `u_c_ab` is the realized converter voltage of the ongoing sampling period and `meas` has the measured signals, and then `compute_output` with the references. An observer (e.g., `SpeedFluxObserver`, `PLL`) gives the feedback signals with `compute_output(u_c_ab, meas)`, and `update(T_s, out)` updates its states.

The vector controllers take their parts as arguments: a reference generator (e.g., `FluxReferenceGenerator`), a control law (e.g., `CurrentController`, `FluxTorqueController`), and an observer. Each part has its own settings, and a custom part needs only the methods and attributes of its protocol (`BaseFluxReferenceGenerator` or `BaseCurrentReferenceGenerator`, `ControlLaw`, `Observer`). In observer-based V/Hz control, only the reference generator is an argument, and a grid-forming controller is one class. All settings are constructor arguments of the class that uses them, with the sampling period `T_s` as the last one. The inner controllers and their parts keep their arguments as attributes of the same name, the parameters `par` of an induction machine as the Γ-model parameters.

### GradNet (`drive/gradnet/`)

Neural-network flux and current maps learned from measured or FEM data, used by the saturated machine models and controllers. The networks are trained with PyTorch in the related package motulator-gradnet and saved as npz files (`GradNetFunction`), which the maps evaluate with NumPy in double precision. The npz format and the activation functions are the interface between the packages. Trained models are in `motulator/drive/data/` and found with `motulator.drive.utils.example_data`.

### Self-commissioning (`drive/commissioning/`)

Standstill identification of machine models. `StandstillTestControlSystem` runs a test controller at a fixed angle `theta`, and the parameters are fitted to the logged signals afterwards. The design note is `docs/source/control/drive/self_commissioning.md`.

## Conventions

- Peak-valued complex space vectors. Suffixes mark the coordinates: `_ab` is stationary and `_dq` rotor coordinates (e.g., `i_s_ab`, `psi_s_dq`). Reference values end in `_ref`. Lowercase `m` denotes electrical and uppercase `M` mechanical quantities (e.g., `w_m = n_p*w_M`, `tau_M`). Signals inside controllers are estimates without a special suffix, while estimated parameter objects are named `est_par`.
- SI units. Per-unit `BaseValues` are only used for plotting.
- NumPy-style docstrings on public classes and functions (rendered by sphinx-autoapi). Line length is 88.
- `BUILDING_DOCS=1` is set during the docs build and disables progress bars.
- Where a concrete class has the plain name, a protocol gets the prefix `Base` (e.g., `BaseCurrentReferenceGenerator`) and a base class for implementations the suffix `Base` (e.g., `ReferenceGeneratorBase`).
- A type that appears in a public signature is exported from a public module. The docs build replaces the private module paths in the API reference by the public ones (`docs/source/api_paths.py`) and stops at a path without a public counterpart.
- Avoid hacks. Do not attach undeclared attributes to objects (e.g., `vars(obj)[...] = ...` or `setattr`), monkey-patch objects, or bypass the type checker to get around an interface. Extend through the existing interfaces instead (subclass methods, dataclass fields, signal groups passed to `ControlSystem.save()`). If a clean solution needs a change in a base class, propose the change rather than working around it.

### Examples

Sphinx-Gallery renders `examples/**/plot_*.py` into the documentation, so their format matters: a module docstring with a title and `=` underline, and `# %%` cell separators followed by comment text. A cell that plots ends with `plt.show()`, since the plotting functions do not show the figures. Scripts not starting with `plot_` are not executed during the docs build. Section order and in-section sorting (by code length) are set in `sphinx_gallery_conf` in `docs/source/conf.py`. Citations such as `[#Qu2012]_` refer to footnotes at the end of the example.
