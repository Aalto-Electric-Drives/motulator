# Controllers

## 2DOF PI Controller

A one-degree-of-freedom (1DOF) proportional-integral (PI) controller acts on the control error only. A two-degrees-of-freedom (2DOF) PI controller has two inputs, the reference and the feedback signal, which allows designing the reference tracking and the disturbance rejection separately {cite}`Sko1996`. The 2DOF PI controller is available in the {class}`motulator.common.control.PIController` class, which is the base class for the {class}`motulator.drive.control.im.SpeedController` and {class}`motulator.grid.control.DCBusVoltageController` classes.

### Typical Structure

[Figure 1](fig:2dof_pi) shows a 2DOF PI controller with an optional feedforward term. Its equivalent state-space form is given by

```{math}
---
label: 2dof_pi
---
    \frac{\D \ui}{\D t} &= \ki\left(r - y\right) \\
    u &= \kt r - \kp y + \ui + \uff
```

where $r$ is the reference signal, $y$ is the measured (or estimated) feedback signal, $\ui$ is the integral state, and $\uff$ is the optional feedforward signal. Furthermore, $\kt$ is the reference-feedforward gain, $\kp$ is the proportional gain, and $\ki$ is the integral gain. Setting $\kt = \kp$ and $\uff = 0$ results in the standard PI controller.

```{figure} ../figs/2dof_pi.svg
---
name: fig:2dof_pi
class: invert-colors-dark
width: 100%
align: center
alt: 2DOF PI controller
---
*Figure 1:* 2DOF PI controller with an optional feedforward term. The operator $1/s$ refers to integration.
```

(disturbance-observer-structure)=

### Disturbance-Observer Structure

The controller {eq}`2dof_pi` can be equally represented using the disturbance-observer structure as

```{math}
---
label: 2dof_pi_disturbance_observer
---
    \frac{\D \ui}{\D t} &= \alphai\left(u - \hat v\right) \\
    \hat v &= \ui - (\kp - \kt)y + \uff \\
    u &= \kt\left(r - y\right) + \hat v
```

where $\alphai = \ki/\kt$ is the redefined integral gain and $\hat v$ is the input-equivalent disturbance estimate. In this structure, the integrator windup is prevented by driving the integrator with the realized output $\bar{u} = \mathrm{sat}(u)$ of the saturating actuator instead of $u$ {cite}`Fra1998`.

### Discrete-Time Algorithm

The discrete-time variant of {eq}`2dof_pi_disturbance_observer` with this anti-windup is

```{math}
---
label: discrete_2dof_pi
---
    \ui(k+1) &= \ui(k) + \Ts \alphai \left[\bar{u}(k) - \hat v(k) \right] \\
    \hat v(k) &= \ui(k) - (\kp - \kt)y(k) + \uff(k) \\
    u(k) &= \kt\left[r(k) - y(k)\right] + \hat v(k) \\
    \bar{u}(k) &= \mathrm{sat}[u(k)]
```

where $\Ts$ is the sampling period and $k$ is the discrete-time index. This algorithm corresponds to the actual implementation in the {class}`motulator.common.control.PIController` class.

(complex-vector-2dof-pi-controller)=

## Complex-Vector 2DOF PI Controller

As shown in [Figure 2](fig:complex_vector_2dof_pi), the 2DOF PI controller presented above can be extended for the control of complex-valued space vectors in a coordinate system rotating at $\omegac$ {cite}`Bri2000`. In the continuous-time domain, the controller in the state-space form is given by

```{math}
---
label: complex_vector_2dof_pi
---
    \frac{\D \uI}{\D t} &= (\kI + \jj\omegac \kT)\left(\mathbf{r} - \mathbf{y}\right) \\
    \mathbf{u} &= \kT\mathbf{r} - \kP\mathbf{y} + \uI + \uFF
```

where $\mathbf{u}$ is the controller output, and the other signals and gains correspond to those in {eq}`2dof_pi`.

```{figure} ../figs/complex_vector_2dof_pi.svg
---
name: fig:complex_vector_2dof_pi
class: invert-colors-dark
width: 100%
align: center
alt: 2DOF complex-vector PI controller with feedforward
---
*Figure 2:* 2DOF complex-vector PI controller with an optional feedforward term.
```

The discrete-time implementation of {eq}`complex_vector_2dof_pi` with the anti-windup, analogous to {eq}`discrete_2dof_pi`, is in the {class}`motulator.common.control.ComplexPIController` class.

The converter voltage is limited by the DC-bus voltage, and the anti-windup uses the realized voltage obtained from the pulse-width modulation (PWM).

## Pulse-Width Modulation

The {class}`motulator.common.control.PWM` class computes the duty ratios using space-vector PWM or the discontinuous PWM methods DPWM0, DPWM1, DPWM2, and DPWM3 {cite}`Hav1999`, with different overmodulation strategies (minimum phase error, minimum magnitude error, six-step {cite}`Bol1997`). Before the duty ratios are computed, the control system ({class}`motulator.common.control.ConverterControlSystem`) advances the angle of the voltage reference by $k_\mathrm{comp} \Ts \omegac$ to compensate for the computational and PWM delays {cite}`Bae2003`. The factor $k_\mathrm{comp}$ is given by the controller: $k_\mathrm{comp} = 3/2$ corresponds to the computational delay of one sampling period and the delay of half a sampling period caused by the zero-order hold, while $k_\mathrm{comp} = 0$ is used by the controllers whose design includes the delays.

The realized voltage is reconstructed from the duty ratios and the measured DC-bus voltage. The observers use the voltage of the ongoing sampling period, while the control laws use the average of the voltages of the previous and ongoing sampling periods. The duty-ratio error caused by the inverter nonlinearities, such as the dead time and the threshold voltages of the power semiconductor devices, can be taken into account, see {class}`motulator.common.control.InverterNonlinearity`. The realized voltage is then corrected for the error, which is also compensated for by feedforward {cite}`Cho1996`.
