# Voltage-Source Converter

## Model

[Figure 1](fig:inverter) shows a three-phase two-level voltage-source converter, where $\udc$ is the DC-bus voltage, $\idc$ is the external DC current, and $\Cdc$ is the DC-bus capacitance. The converter can operate both as an inverter and a rectifier, depending on the direction of the power flow. The model is provided in the {class}`motulator.common.model.VoltageSourceConverter` class. Without the switches, the converter is a six-pulse diode bridge, see [Diode Bridge](sec:diode_bridge).

```{figure} ../figs/inverter.svg
---
name: fig:inverter
class: invert-colors-dark
width: 100%
align: center
alt: Three-phase two-level voltage-source converter
---
*Figure 1:* Three-phase two-level voltage-source converter. The negative potential of the DC bus is marked with N and the output terminals with a, b, and c.
```

Assuming ideal switches and diodes, the converter can be modeled with the equivalent circuit shown in [Figure 2](fig:pwm_inverter), in which the legs are modeled as changeover switches. Each changeover switch is connected to either the negative or the positive potential of the DC bus. The state of each switch is defined using the switching state, which, using phase $a$ as an example, is $\qA = 0$ when the switch is connected to the negative potential and $\qA = 1$ when the switch is connected to the positive potential.

```{figure} ../figs/pwm_inverter.svg
---
name: fig:pwm_inverter
class: invert-colors-dark
width: 100%
align: center
alt: Voltage-source converter and carrier comparison
---
*Figure 2:* Equivalent circuit of a three-phase voltage-source converter, connected to a generic three-phase load. The neutral point of the load is marked with n. In this example, the positions of the changeover switches correspond to the instantaneous switching states $\qA = 1$, $\qB = 0$, and $\qC = 0$.
```

By default, the DC-bus voltage is constant, i.e., the DC-bus capacitor is replaced with a constant DC voltage source. Alternatively, the converter can be fed from the DC-bus model {class}`motulator.common.model.DCBus`, which is given to the system model, e.g., `Drive(..., dc_bus=dc_bus)`. If the DC bus is fed from an external current source $\idc$, the DC-bus dynamics are

```{math}
---
label: DC_bus_model
---
    \Cdc \frac{\D \udc}{\D t} = \idc - \idc'
```

where the converter-side DC current depends on the phase currents $\iA$, $\iB$, and $\iC$ as

```{math}
---
label: DC_current
---
    \idc' = \qA \iA + \qB \iB + \qC \iC
```

Several converters can share the DC bus, e.g., the grid-side and machine-side converters of a drive with an active front end. The DC bus is then given to all their system models, which are combined into a {class}`motulator.common.model.CompositeModel`, and the DC currents $\idc'$ of all the converters are subtracted from the external current $\idc$, see {doc}`/drive_examples/grid_connection/plot_2kw_ipmsm_afe_cvc`. The DC bus can also be fed from a diode bridge, see [Diode Bridge](sec:diode_bridge).

Loads and sources, e.g., a battery, are connected to the DC bus as `DCBus(..., loads={"battery": battery})`. The currents they feed to the DC bus are added to the external current $\idc$.

## Gate Blocking

The control system can block the gates of the converter, see `set_enable` of {class}`motulator.common.control.ControlSystem`:

```python
ctrl.set_enable(lambda t: t >= 0.05)  # Gates blocked before 0.05 s
```

While the gates are blocked, all the switches are open, and the antiparallel diodes conduct according to the phase currents, each with the voltage drop $u_\mathrm{th}$. A leg without current floats, and its voltage follows from the AC port of the load, see {class}`motulator.common.model.ACPort`. The machine and filter models provide the port, except the machine models with core losses. A spinning machine coasts at open circuit if its voltage is below the DC-bus voltage, and it feeds the DC bus through the diodes otherwise, as does the grid when the DC bus is charged at the start-up. The gate enable is saved as `enabled` in the converter time series and in the reference signals of the control system. See {doc}`/drive_examples/current_vector/plot_2kw_ipmsm_blocked_cvc` and {doc}`/grid_examples/grid_following/plot_10kva_startup_gfl` for examples.

(sec:diode_bridge)=

## Diode Bridge

A six-pulse diode bridge is a converter without the switches, i.e., with permanently blocked gates. It is modeled in the {class}`motulator.common.model.DiodeBridge` class. The diodes conduct as described above, so the commutation of the current between the legs, including the overlap of the conduction intervals, follows from the inductance of the load, e.g., of an AC filter and the grid. A diode bridge connected to the grid is modeled with the {class}`motulator.grid.model.GridConverterSystem` class, see [Figure 3](fig:diode_bridge). The model can share its DC bus with other models, e.g., with a drive, see {doc}`/drive_examples/grid_connection/plot_2kw_im_diode_vhz`.

A diode bridge can also feed a DC load through a DC choke, see {class}`motulator.common.model.DCPort`, and gating its devices models a thyristor bridge, see {class}`motulator.common.model.DiodeBridge`.

```{figure} ../figs/diode_bridge.svg
---
name: fig:diode_bridge
class: invert-colors-dark
width: 100%
align: center
alt: Six-pulse diode bridge supplied from the grid through AC inductors
---
*Figure 3:* Six-pulse diode bridge supplied from the grid through the inductors of an L filter. The DC-side terminals correspond to those of the converter in [Figure 1](fig:inverter).
```

## Carrier Comparison

In pulse-width modulation (PWM), carrier comparison is commonly used to generate instantaneous switching state signals $\qA$, $\qB$, and $\qC$ from duty ratios $\dA$, $\dB$, and $\dC$. The duty ratios can take any value in the range [0, 1], while the switching states are either 0 or 1.

[Figure 4](fig:carrier_comparison) shows the principle of carrier comparison, implemented in the {class}`motulator.common.model.CarrierComparison` class. It is given to the converter model as its modulator, e.g., `VoltageSourceConverter(u_dc, CarrierComparison())`, and it also includes the computational delay of the control system, one sampling period by default.

```{figure} ../figs/carrier_comparison.svg
---
name: fig:carrier_comparison
class: invert-colors-dark
width: 100%
align: center
alt: Carrier comparison
---
*Figure 4:* Carrier comparison. The duty ratios $\dA$, $\dB$, and $\dC$ are constant over the sampling period $\Ts$. The carrier signal is the same for all three phases and varies between 0 and 1.
```

The modulator parameter `t_d` delays the turn-on of each switch. During this dead time, both switches of the leg are off, and the direction of the phase current determines the leg state. The converter parameter `u_th` is the threshold voltage of the power semiconductor devices, assumed equal for the switches and the diodes, which reduces each phase voltage by `u_th*sign(i)`. The effects of the dead time and the threshold voltage are analyzed in {cite}`Cho1996`.

The space vector does not depend on the reference potential of the phase voltages, since changing it shifts all the phase voltages equally. Hence, the converter voltage vector in stationary coordinates is

```{math}
---
label: carrier_comparison
---
\ucs &= \frac{2}{3}\left(\uAn + \uBn\e^{\jj 2\pi/3} + \uCn\e^{\jj 4\pi/3}\right) \\
&= \frac{2}{3}\left(\uAN + \uBN\e^{\jj 2\pi/3} + \uCN\e^{\jj 4\pi/3}\right) \\
&= \underbrace{\frac{2}{3}\left(\qA + \qB\e^{\jj 2\pi/3} + \qC\e^{\jj 4\pi/3}\right)}_{\qcs}\udc
```

where $\qcs$ is the switching-state space vector. The carrier comparison is compatible with all standard PWM methods, such as space-vector PWM and discontinuous PWM {cite}`Hol1994,Hav1999`, see {class}`motulator.common.control.PWM`.

## Switching-Cycle Averaging

If the switching ripple is not of interest in simulations, the carrier comparison can be replaced with zero-order hold (ZOH) of the duty ratios. In this case, the output voltage vector is

```{math}
---
label: switching_cycle_averaging
---
    \ucs = \underbrace{\frac{2}{3}\left(\dA + \dB\e^{\jj 2\pi/3} + \dC\e^{\jj 4\pi/3}\right)}_{\dcs}\udc
```

where $\dcs$ is the duty ratio space vector. The {class}`motulator.common.model.ZOH` modulator is the default of the converter models, used in most {doc}`/drive_examples/index` and {doc}`/grid_examples/index` examples.

With the dead time, the ZOH averages the on-times of the switches over each half carrier period, and the current-direction function `sign` determines the leg state in the blanked fraction. The phase current charges the output capacitance of the leg during the dead time, which reduces the effect of the dead time at low currents {cite}`Bed2015`. This effect is modeled by the smooth current-direction function {class}`motulator.common.utils.SmoothSign`. The {class}`motulator.common.control.InverterNonlinearity` class gives the corresponding duty-ratio error for the control system, including the threshold voltage.
