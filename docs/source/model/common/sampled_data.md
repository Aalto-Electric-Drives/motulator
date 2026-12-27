# Sampled-Data Systems

Machine drives and grid converter systems are sampled-data systems, consisting of a continuous-time system and a discrete-time control system as well as the interfaces between them {cite}`Fra1998,Bus2015`. [Figure 1](fig:system) shows a generic example system. The same architecture is used in *motulator*. The default solver is the explicit Runge-Kutta method of order 5(4) from [scipy.integrate.solve_ivp](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html).

```{figure} ../figs/system.svg
---
name: fig:system
class: invert-colors-dark
width: 100%
align: center
alt: Block diagram of a sampled-data system
---
*Figure 1:* Block diagram of a sampled-data system. Discrete signals and systems are shown in blue. Continuous signals and systems are shown in red.
```

The continuous-time system model typically comprises a power converter model along with other subsystem models, such as an electric machine model or a grid model. In addition to the inputs $\mathbf{q}(t)$ from the control system, the continuous-time system may have external continuous-time inputs $\mathbf{e}(t)$, such as a load torque or a current fed to the DC bus. After the simulation, all continuous-time states $\mathbf{x}(t)$ are available for post-processing and plotting. In the {doc}`/drive_examples/index` and {doc}`/grid_examples/index` examples, the instances of continuous-time system model classes are named `mdl`.

A discrete-time control system (named `ctrl` in the examples) contains control algorithms, such as a speed controller and a current controller. The reference signals $\mathbf{r}(k)$ could contain, e.g., a speed reference of an electric machine or a power reference of a grid converter. The feedback signals $\mathbf{y}(k)$ typically contain at least the measured DC-bus voltage and converter phase currents.

The feedback signals are sampled from sensors, which are subsystems of the continuous-time system model, see {class}`motulator.common.model.Sensor`. A sensor can model a bandwidth, a gain error, an offset, and noise. By default, the sensors are ideal, see, e.g., {class}`motulator.drive.model.DriveSensors`. Further sensors and other subsystems can be added to a system model with {meth}`motulator.common.model.Model.extend`.

Discrete-time control systems typically have a computational delay of one sampling period. By default, the measurements are sampled and the duty ratios updated twice per carrier period (double update), so the sampling period is half the carrier period. The modulator of the converter model selects single update (`single_update`), the computational delay (`delay`), and a delay of the sampling instant (`sampling_delay`), see {class}`motulator.common.model.Modulator` and {doc}`/drive_examples/flux_vector/plot_2kw_ipmsm_sampling_delay_fvc`. [Figure 1](fig:system) includes carrier comparison, which can be replaced with zero-order hold (ZOH), see {doc}`/model/common/converters`.

A system with several converters, e.g., a drive with an active front end, is modeled as a {class}`motulator.common.model.CompositeModel`, which combines the models sharing a subsystem, such as a DC bus. Each controlled converter has its own modulator and control system. The control systems may have different sampling periods, and their sampling instants need not be synchronized, see {class}`motulator.common.model.Simulation`.
