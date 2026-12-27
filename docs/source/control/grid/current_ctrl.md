# Current Control

Synchronous-frame two-degrees-of-freedom (2DOF) proportional-integral (PI) current control can be used in grid converters {cite}`Har2015`. This control structure allows compensating for the cross-coupling originating from rotating coordinates as well as improving disturbance rejection. A 2DOF PI current controller is available in the {class}`motulator.grid.control.CurrentController` class, which uses {class}`motulator.common.control.ComplexPIController`.

```{note}
This controller design assumes an L filter, but it can also be applied with LCL filters (see the {doc}`/grid_examples/grid_following/plot_10kva_lcl_gfl` example).
```

[Figure 1](fig:gfl_ctrl) shows grid-following control, implemented in the {class}`motulator.grid.control.CurrentVectorController` class. The {class}`motulator.grid.control.CurrentReferenceGenerator` class computes the current reference from the active-power and reactive-power references. The PLL, see {doc}`/control/grid/pll`, provides the feedback signals for the current controller, which is considered in the following.

```{figure} ../figs/gfl_ctrl.svg
---
name: fig:gfl_ctrl
class: invert-colors-dark
width: 100%
align: center
alt: Grid-following control
---
*Figure 1:* Grid-following control. The PLL transforms the measured converter current $\ics$ into the estimated PCC voltage coordinates and estimates the angle $\thetac$ and the angular speed $\omegac$ of these coordinates. The PCC voltage estimate $\hatug$ is used to compute the current reference and as feedforward in the current controller.
```

## 2DOF PI Controller

The controller is designed in the continuous-time domain with the complex-vector design {cite}`Bri2000`, see {ref}`complex-vector-2dof-pi-controller`, and implemented in discrete time. In state-space form, it is

```{math}
---
label: grid_cc
---
    \frac{\D \mathbf{u}_\mathrm{i}}{\D t} &= (\kI + \jj\omegac\kT )\left(\icref - \ic\right) \\
    \ucref &= \kT\icref - \kP\ic + \mathbf{u}_\mathrm{i}
```

where $\ucref$ is the output of the controller, i.e., the converter voltage reference, $\ic$ is the measured converter current, $\icref$ is the converter current reference, $\mathbf{u}_\mathrm{i}$ is the integral state, and $\omegac$ is the angular speed of the coordinate system, obtained from the PLL (equal to $\hatomegag$ in the steady state). Furthermore, $\kT$ is the reference-feedforward gain, $\kP$ is the proportional gain, and $\kI$ is the integral gain. The feedforward of the PCC voltage estimate, see [Figure 1](fig:gfl_ctrl), is omitted here.

## Closed-Loop System Analysis

Consider the grid model in synchronous coordinates

```{math}
---
label: L_filt_sync
---
    L\frac{\D\ic}{\D t} = \uc - \ug - \jj \omegac L \ic
```

where $\uc$ is the converter output voltage, $\ug$ is the grid (or PCC) voltage, and $L$ is the inductance. Ideal converter voltage production $\uc = \ucref$ and accurate parameter estimates are assumed. Using {eq}`grid_cc` and {eq}`L_filt_sync`, the closed-loop system in the Laplace domain becomes

```{math}
---
label: closed_loop_current_control_grid
---
    \ic(s) = \mathbf{G}_\mathrm{c}(s)\icref(s) - \mathbf{Y}_\mathrm{c}(s)\ug(s)
```

The reference-tracking transfer function is

```{math}
---
label: Gc_grid
---
    \mathbf{G}_\mathrm{c}(s) = \frac{(s + \jj\omegag) \kT + \kI }{L s^2 + (\kP + \jj\omegag L) s + \kI + \jj\omegag \kT}
```

where the closed-loop poles can be arbitrarily placed by means of the gains. The zero can be placed by means of the reference-feedforward gain $\kT$. The disturbance rejection depends on the closed-loop admittance

```{math}
---
label: Yc_grid
---
    \mathbf{Y}_\mathrm{c}(s) = \frac{s}{L s^2 + (\kP + \jj\omegag L) s + \kI + \jj\omegag \kT}
```

## Gain Selection

Consider the gains

```{math}
---
label: grid_cc_gain_selection
---
    \kP = (\alphac + \alphai) \hat L \qquad
    \kI = \alphac \alphai \hat L \qquad
    \kT = \alphac \hat L
```

where $\alphac$ is the closed-loop reference-tracking bandwidth, $\alphai$ is the integral-action bandwidth, and $\hat L$ is the inductance estimate. Assuming accurate parameter estimates, the closed-loop transfer functions {eq}`Gc_grid` and {eq}`Yc_grid` reduce to

```{math}
---
label: Gc_Yc_grid
---
    \mathbf{G}_\mathrm{c}(s) = \frac{\alphac}{s + \alphac} \qquad
    \mathbf{Y}_\mathrm{c}(s) = \frac{s}{L (s + \alphac)(s + \alphai + \jj\omegag)}
```

It can be seen that this design results in the first-order reference-tracking dynamics. Furthermore, one pole is placed at the real axis at $s = -\alphac$ and another pole at $s= -\alphai - \jj\omegag$. This gain selection is used in the {class}`motulator.grid.control.CurrentController` class.

The pulse-width modulator ({class}`motulator.common.control.PWM`) limits the converter voltage, and the anti-windup of {class}`motulator.common.control.ComplexPIController` uses the realized voltage.
