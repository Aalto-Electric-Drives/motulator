---
name: motulator
description: Simulate and analyze electric motor drives and grid converters with the motulator Python package. Use this skill when the user mentions motulator, when the code imports it, or when it is installed in the project and the user asks to simulate an electric drive or a grid converter, e.g., an induction, synchronous reluctance, or permanent-magnet machine, V/Hz, vector, or sensorless control, a direct-on-line start, or a grid-following or grid-forming converter. Do not use it when the user works with another simulation tool or with their own simulation model.
---

# motulator

*motulator* simulates continuous-time models of machine drives and grid converters together with their discrete-time control systems. A simulation is an ordinary Python script, so write one, run it, and keep it as the result.

## Read the installed version, not your memory

The API changes in every minor release, so names you remember are often outdated. Find the installed version and its location first:

```bash
python -c "import importlib.metadata as m, motulator; print(m.version('motulator'), motulator.__path__[0])"
```

The installed package has the code and its docstrings. The examples and the documentation are only in the repository. If the location is in a clone of the repository (an editable installation), use the examples and the documentation of that clone, since they match the code. Otherwise, clone the tag of the installed version into a temporary directory, outside the user's project:

```bash
git clone --depth 1 --branch v<version> https://github.com/Aalto-Electric-Drives/motulator <directory>
ls <directory>/examples/*/*
```

- `examples/drive/`: `vhz`, `current_vector`, `flux_vector`, `signal_inj`, `commissioning`, `grid_connection` (direct-on-line start, diode bridge, active front end), `extending` (custom controller, observer, and mechanical model)
- `examples/grid/`: `grid_following`, `grid_forming`
- `docs/source/model/` and `docs/source/control/`: the equations, the assumptions, and the original papers

Start from the example closest to the task and change what the task needs. The file names tell the machine or converter, its rating, and the method, e.g., `plot_2kw_ipmsm_fvc.py`. Its controller settings have been tuned together for the system of the example, so they are the best starting point, but they are not guaranteed to work in another system. If the ratings, the machine, the filter, the grid, or the operating range differ, check the response and retune if needed, and tell the user which settings you changed and why.

The public names are in `motulator.drive` (`model`, `control.sm`, `control.im`, `utils`, `commissioning`, `gradnet`), `motulator.grid` (`model`, `control`, `utils`), and `motulator.common` (`model`, `control`, `utils`), which has the shared base classes and helper functions. Modules starting with an underscore are private: read them, but import from the public ones.

## Conventions

- Units are SI, and angles are in radians. Per-unit values are only for plotting, with `utils.BaseValues`.
- Space vectors are complex and peak-valued. Nameplate values are rms, with line-to-line voltage, and `utils.NominalValues` takes them as such. `BaseValues.from_nominal` converts them to peak values. Current limits such as `i_s_max` are peak values, so 1.5 times the rated current is `1.5*base.i`.
- The suffix `_ab` marks stationary and `_dq` rotor coordinates, and `_ref` a reference. `w_M` is the mechanical and `w_m = n_p*w_M` the electrical angular speed.
- Per-unit torque refers to the base torque, which differs from the rated torque.

## Settings that are easy to miss

- The vector controllers are sensorless by default. For sensored control, give the controller the argument `observer=control.SpeedFluxObserver(est_par, sensorless=False)`, and add the sensor to the model: `model.DriveSensors(theta_M=model.Sensor())` for a synchronous machine, `w_M` for an induction machine.
- If you change the sampling period `T_s` of the controller, give the same `T_s` also to the parts that have this argument, e.g., the observer.
- By default, the converter produces the average voltage over each sampling period. Switching ripple needs the carrier comparison as the modulator of the converter.
- The controller has its own parameter object. Passing the parameters of the model means perfect parameter estimates, which is worth telling the user.

## Results

- `res.mdl` has the continuous-time signals of the physical system, e.g., `res.mdl.mechanics.w_M`. `res.ctrl.fbk` and `res.ctrl.ref` have the sampled signals of the controller. In sensorless control, `res.ctrl.fbk.w_M` is an estimate, so evaluate the performance from `res.mdl`.
- The phases differ during transients, and the magnitude of a space vector is not a phase value. Take the peak of a phase current over all three phases, `complex2abc(i)` from `motulator.common.utils`. Compare peak values with peak values and rms values with rms values.
- The points of `res.mdl.t` are not evenly spaced, so `np.mean` gives wrong averages. Compute the means and the harmonics over the last period with `harmonics(t, x, f, n)` from `motulator.common.utils`. The order 0 gives the mean, and an rms value is the square root of the mean of the squared signal.
- A simulation that fails numerically gives only a warning and a truncated result. Check `res.success`.
- The plotting functions return their axes and do not show the figure. Call `plt.show()`, or without a display, set `MPLBACKEND=Agg` and save the figure with `plt.savefig`.

Before reporting, look at the figure and check the numbers against physics: the torque balances the load in steady state, the currents and voltages stay within their limits, and the power agrees with the torque and speed. If something does not fit, find out why first, and give a cause only after checking it with a number or with a simulation where only that factor is changed. In particular, if a controller oscillates, loses synchronism, or exceeds a limit, find out whether the reason is its settings, its references, or a physical limit: compare the settings with the examples, and calculate whether the requested operating point is feasible within the limits.

## Machine and converter parameters

Never make up parameters, since the result then describes no real machine. Use the values of the user, of a cited publication, or of a motulator example, and tell which. If the user gives only nameplate data, take the example with the closest rating, and say that the equivalent-circuit parameters are those of the example machine, not of the user's machine.

## Own controllers and models

Control systems are composed of objects, so a new method is usually one new class with the methods of the part it replaces, passed in its place: a speed controller to `VectorControlSystem`, a reference generator or a current controller to `CurrentVectorController`, an observer to `FluxVectorController`, or a complete inner controller in place of `FluxVectorController`. The protocols (e.g., `ControlLaw`, `Observer`, and `VectorController`) list the required methods. A new system model is a class derived from `Subsystem`, and a converter from `ControlledConverter`. A sensor or another subsystem is added to an existing system model with `mdl.extend`, and a load or source to the DC bus with `DCBus(..., loads=...)`. Start from the examples in `examples/drive/extending/`. The fields of the reference and feedback dataclasses, and those of the inputs, states, and outputs of the subsystems, are saved automatically to the results. Do not patch existing objects or edit the installed package.
