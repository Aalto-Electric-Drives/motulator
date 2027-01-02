# Disturbance-Observer-Based Grid-Forming Control

This page describes disturbance-observer-based grid-forming control {cite}`Nur2024`, available in the {class}`motulator.grid.control.ObserverBasedGridController` class. It can be configured to behave practically identically to reference-feedforward power-synchronization control (PSC) {cite}`Har2020`, as the examples {doc}`/grid_examples/grid_forming/plot_13kva_rfpsc_gfm` and {doc}`/grid_examples/grid_forming/plot_13kva_do_gfm` show, but it is easier to analyze and to extend with other operating modes.

## System Model

First, the system is modeled in general coordinates, whose angle with respect to the stationary coordinates is $\thetac$ and the angular speed is $\omegac = \D\thetac/\D t$. The dynamics of the inductor current $\ic$ and the grid voltage $\ug$ are modeled as

```{math}
---
label: system_model1
---
L\frac{\D \ic}{\D t} &= \uc - \ug - \jj\omegac L \ic \\
\frac{\D\ug}{\D t} &= \jj(\omegag - \omegac)\ug
```

where $L$ is the inductance and $\omegag$ is the grid angular frequency. The grid voltage $\ug$ is modeled as a disturbance, as in the {doc}`/control/grid/pll`. The active power fed to the grid is

```{math}
---
label: power1
---
\pg = \frac{3}{2}\RE\{\ug\ic^*\}
```

The quasi-static converter voltage is defined as

```{math}
---
label: quasi_static_converter_voltage
---
\vc = \ug + \jj\omegag L \ic
```

This voltage is controllable, and it equals the converter output voltage $\uc$ in the steady state. The disturbance-observer-based grid-forming control regulates the voltage magnitude $|\vc|$ and the power $p_\mathrm{g}$ fed to the grid.

## Control System

The control system consists of a disturbance observer and a control law, see [Figure 1](fig:do_gfm_ctrl). The disturbance observer estimates the quasi-static converter voltage and the power fed to the grid. The control law generates the converter voltage reference based on the estimated quasi-static converter voltage and power. The disturbance observer also provides the integral action for the control law. This control structure allows seamless switching between grid-forming and grid-following modes {cite}`Nur2024`. The grid-forming mode is considered first.

```{figure} ../figs/do_gfm_ctrl.svg
---
name: fig:do_gfm_ctrl
class: invert-colors-dark
width: 100%
align: center
alt: Disturbance-observer-based grid-forming control
---
*Figure 1:* Disturbance-observer-based grid-forming control. The observer transforms the measured converter current $\ics$ into the controller coordinates, rotating at the nominal grid angular frequency, and estimates the quasi-static converter voltage $\hatvc$ and the power $\hatpg$. The observer uses the realized voltage obtained from the PWM, taking into account the voltage limitation and the computational delay. The control law also uses the converter current for the transparent current limitation.
```

### Disturbance Observer

Based on {eq}`system_model1`--{eq}`quasi_static_converter_voltage`, a disturbance observer for the grid voltage can be formed {cite}`Nur2024,Kuk2021,Fra1998`

```{math}
---
label: disturbance_observer_gfm
---
\frac{\D \hatug}{\D t} &= \jj (\hatomegag - \omegac)\hatug + \alphao\left(\uc - \hat L \frac{\D \ic}{\D t} - \jj \omegac \hat L \ic - \hatug \right) \\
\hatvc &= \hatug + \jj\hatomegag \hat L \ic \\
\hatpg &= \frac{3}{2}\RE\{\hatvc\ic^*\}
```

where $\hatomegag$ is the angular frequency of the grid-voltage model, which equals the nominal grid angular frequency $\omega_\mathrm{nom}$, and estimates are marked with hat. In {cite}`Nur2024`, this observer is expressed with $\hatvc$ as the state variable, in which case the observer gain is $\alphao - \jj\hatomegag$.

### Control Law

A nonlinear state feedback law is used

```{math}
---
label: control_law_gfm
---
\ucref = \hatvc + \kP (\pgref - \hatpg) + \kV (\vcref - \hatabsvc)
```

where $\pgref$ is the active-power reference, $\vcref$ is the converter voltage magnitude reference, and $\hatabsvc = |\hatvc|$ is the magnitude. The complex gains for the active-power and converter-voltage-magnitude channels, respectively, are selected as

```{math}
---
label: gain_selection_gfm
---
\kP = \kp \frac{\hatvc}{\hatabsvc} \qquad
\kV = (1 - \jj k_\mathrm{v}) \frac{\hatvc}{\hatabsvc} \qquad
\kp = \frac{2\alphap\hat L}{3\vcref} \qquad
k_\mathrm{v} = \frac{\alphav}{\omega_\mathrm{nom}}
```

where $\alphap$ and $\alphav$ are the bandwidths of the active-power and voltage control, respectively. If the inductance exceeds its estimate, the bandwidth of the active-power control decreases to approximately $\alphap\hat L/L$ {cite}`Nur2024`. The product $\alphap\hat L$ corresponds to the active resistance of reference-feedforward PSC.

### Implementation Aspects

The implementation uses controller coordinates rotating at the angular frequency of the grid-voltage model, $\omegac = \hatomegag$. The disturbance observer is implemented in discrete time, using the hold-equivalent model of {eq}`system_model1` in these coordinates. Over the sampling period, the coordinates rotate at the constant angular speed $\hatomegag$, the realized converter voltage is constant in stationary coordinates, and the grid voltage is constant in the controller coordinates. Using the inductance estimate, the model becomes

```{math}
---
label: hold_equivalent_gfm
---
\ic(k+1) = \Phi\ic(k) + \gamma_\mathrm{c}\uc(k) + \gamma_\mathrm{g}\ug(k)
```

where $\uc(k)$ is the realized voltage averaged over the sampling period from $k$ to $k + 1$ and

```{math}
---
label: hold_equivalent_coeff_gfm
---
\Phi = \e^{-\jj\hatomegag\Ts} \qquad
\gamma_\mathrm{c} = \frac{\Ts\Phi}{\hat L} \qquad
\gamma_\mathrm{g} = \frac{\Phi - 1}{\jj\hatomegag\hat L}
```

Each vector $\mathbf{x}(k)$ is in the controller coordinates at the instant $k$. The grid voltage solved from this model corresponds to the term $\uc - \hat L\D\ic/\D t - \jj\omegac\hat L\ic$ in the observer {eq}`disturbance_observer_gfm`, whose discrete-time counterpart is

```{math}
---
label: disturbance_observer_discrete_filter_gfm
---
\hatug(k) = \hatug(k-1) + \left(1 - \e^{-\alphao\Ts}\right)\left[\frac{\ic(k) - \Phi\ic(k-1) - \gamma_\mathrm{c}\uc(k-1)}{\gamma_\mathrm{g}} - \hatug(k-1)\right]
```

The pole $\e^{-\alphao\Ts}$ of the estimation-error dynamics corresponds to the pole $-\alphao$ of {eq}`disturbance_observer_gfm`. In the implementation, the same observer is expressed using the predicted current $\hatic$,

```{math}
---
label: disturbance_observer_discrete_gfm
---
\hatug(k) &= \hatug(k-1) + k_\mathrm{o}\left[\ic(k) - \hatic(k)\right] \\
\hatic(k+1) &= \Phi\ic(k) + \gamma_\mathrm{c}\uc(k) + \gamma_\mathrm{g}\hatug(k)
```

where $k_\mathrm{o} = (1 - \e^{-\alphao\Ts})/\gamma_\mathrm{g}$. The estimates $\hatvc$ and $\hatpg$ are obtained from {eq}`disturbance_observer_gfm`, and the control law {eq}`control_law_gfm` is used as such. If the converter voltage is unknown, as with blocked gates, $\uc(k) = -(\gamma_\mathrm{g}/\gamma_\mathrm{c})\ugmeas(k)$ is used, where $\ugmeas$ is the measured PCC voltage. With this voltage, the current of the model {eq}`hold_equivalent_gfm` is constant in stationary coordinates. The observer is thus synchronized with the grid before the gates are released.

The control system is implemented in the {class}`motulator.grid.control.ObserverBasedGridController` class. Its parts are a disturbance observer ({class}`motulator.grid.control.DisturbanceObserver`) and a current reference generator, which share the parameters given in {class}`motulator.grid.control.GridConverterPars`. The control law is realized as described below. An optional series-resistance estimate $\hat R$ adds the voltage drop $\hat R\ic$ to the grid-voltage estimate in the current prediction and to the control law. The bandwidths $\alphao = \alphap = \alphav = 1$ p.u. can be used. The inductance estimate can be set close to the lowest expected inductance, e.g., $\hat L = 0.15$ p.u. It should not exceed the total inductance, in order to maintain synchronism during deep grid-voltage sags. This method can also be used with LCL filters, similarly to reference-feedforward PSC, if the sampling frequency is sufficiently high compared with the resonance frequency of the filter. The design of the control law does not take the resonance and the computational and modulation delays into account.

## Current and Active-Power Limitation

The control law {eq}`control_law_gfm` is realized through the limited current reference $\icref$, i.e., using transparent current control {cite}`Nur2024`,

```{math}
---
label: transparent_current_control_gfm
---
\ucref = \hatvc + k_\mathrm{c}(\icref - \ic)
```

where $k_\mathrm{c} = \alpha_\mathrm{c}\hat L$ is the current-control gain and $\alpha_\mathrm{c}$ is the current-control bandwidth. This proportional current control is common to all the modes, and the reference generator of the mode gives the current reference. During a grid-voltage sag, the active-power reference may exceed the power that can be transferred to the grid within the current limit, and the converter may lose synchronism. Therefore, the active-power reference is also limited, prioritizing the reactive current, similarly to {cite}`Maa2026`.

In the coordinates aligned with $\hatvc$, the correction of the reactive current is applied first,

```{math}
---
label: reactive_current_limitation_gfm
---
\mathbf{i}_\mathrm{c}' = i_\mathrm{d}' + \jj i_\mathrm{q}' = \mathrm{sat}\left[\ic - \frac{\jj k_\mathrm{v}}{k_\mathrm{c}}(\vcref - \hatabsvc), \, i_\mathrm{max}\right]
```

where $i_\mathrm{max}$ is the maximum converter current (peak value) and $\mathrm{sat}(\cdot, x_\mathrm{max})$ limits the magnitude of its argument to $x_\mathrm{max}$, keeping the direction or the sign. The rest of the current limit is available for the active current and the active power,

```{math}
---
label: active_power_limitation_gfm
---
i_\mathrm{d,lim} &= \sqrt{i_\mathrm{max}^2 - (i_\mathrm{q}')^2} \\
\bar p_\mathrm{g}^\mathrm{ref} &= \mathrm{sat}\left(\pgref, \, \frac{3}{2}\hatabsvc i_\mathrm{d,lim}\right) \\
i_\mathrm{d}^\mathrm{ref} &= \mathrm{sat}\left\{i_\mathrm{d}' + \frac{1}{k_\mathrm{c}}\left[\kp(\bar p_\mathrm{g}^\mathrm{ref} - \hatpg) + \vcref - \hatabsvc\right], \, i_\mathrm{d,lim}\right\}
```

The current reference is $\icref = i_\mathrm{d}^\mathrm{ref} + \jj i_\mathrm{q}'$. Since $\hatpg = (3/2)\hatabsvc i_\mathrm{d}$, the power limit corresponds to the active current $i_\mathrm{d,lim}$. If no limit is active, the control law {eq}`control_law_gfm` is obtained. This current reference is generated in the {class}`motulator.grid.control.GridFormingReferenceGenerator` class.

Omitting the resistances, operation at the current limit and at the voltage reference is possible if

```{math}
---
label: current_limit_condition_gfm
---
|\vcref - u_\mathrm{g}| \leq \omegag L i_\mathrm{max} \leq \vcref + u_\mathrm{g}
```

where $u_\mathrm{g} = |\ug|$. If the lower bound is not met, e.g., during a deep sag in a strong grid, the whole current is used to support the voltage and the active power is zero. The upper bound may be exceeded during a deep sag in a very weak grid, which may lead to a loss of synchronism. The operation during a sag is demonstrated in the example {doc}`/grid_examples/grid_forming/plot_13kva_do_gfm`.

## Grid-Following Mode

In the grid-following mode, the active power and the reactive power fed to the grid are controlled {cite}`Nur2024`. The reactive-power estimate is $\hat q_\mathrm{g} = (3/2)\IM\{\hatug\ic^*\}$, and the control law is

```{math}
---
label: control_law_gfl
---
\ucref = \hatvc + \mathbf{k}_\mathrm{pq}\left[\pgref - \hatpg - \jj(q_\mathrm{g}^\mathrm{ref} - \hat q_\mathrm{g})\right]
```

where $q_\mathrm{g}^\mathrm{ref}$ is the reactive-power reference. The complex gain is aligned with the grid-voltage estimate,

```{math}
---
label: gain_selection_gfl
---
\mathbf{k}_\mathrm{pq} = \frac{2\alphap\hat L}{3\hatabsug} \frac{\hatug}{\hatabsug}
```

where $\hatabsug = |\hatug|$ and $\alphap$ is the bandwidth of the active- and reactive-power control. Since $\hatpg + \jj\hat q_\mathrm{g} = (3/2)\hatug\ic^*$, the control law {eq}`control_law_gfl` equals the proportional current control law

```{math}
---
label: current_control_gfl
---
\ucref = \hatvc + \alphap\hat L(\mathbf{i}_\mathrm{pq}^\mathrm{ref} - \ic) \qquad
\mathbf{i}_\mathrm{pq}^\mathrm{ref} = \frac{2}{3}\frac{\pgref - \jj q_\mathrm{g}^\mathrm{ref}}{\hatug^*}
```

where $\mathbf{i}_\mathrm{pq}^\mathrm{ref}$ is the current corresponding to the power references. The control law is realized by means of the transparent current control {eq}`transparent_current_control_gfm`, using the current reference

```{math}
---
label: current_limitation_gfl
---
\icref = \mathrm{sat}\left[\ic + \frac{\alphap}{\alphac}\left(\bar{\mathbf{i}}_\mathrm{pq}^\mathrm{ref} - \ic\right), \, i_\mathrm{max}\right] \qquad
\bar{\mathbf{i}}_\mathrm{pq}^\mathrm{ref} = \mathrm{sat}\left(\mathbf{i}_\mathrm{pq}^\mathrm{ref}, \, i_\mathrm{max}\right)
```

If no limit is active, the control law {eq}`current_control_gfl` is obtained. This current reference is generated in the {class}`motulator.grid.control.GridFollowingReferenceGenerator` class. The disturbance observer provides the integral action in both modes, and the reference generators of these modes have no states. Therefore, the mode can be changed during the operation {cite}`Nur2024`, which is done by replacing the reference generator of the controller, see the example {doc}`/grid_examples/grid_forming/plot_13kva_do_gfm_modes`.

## Unbalanced Grids

The disturbance model {eq}`system_model1` assumes a balanced grid voltage. In unbalanced grids, the grid voltage also contains a negative-sequence component. The method in {cite}`Maa2026` extends the disturbance model accordingly: in the coordinates rotating at the nominal grid angular frequency, $\hatomegag = \omega_\mathrm{nom}$, the positive-sequence component $\mathbf{u}_\mathrm{g+}$ is modeled as constant and the negative-sequence component $\mathbf{u}_\mathrm{g-}$ as rotating at the angular speed $-2\hatomegag$. Then, the hold-equivalent model {eq}`hold_equivalent_gfm` becomes

```{math}
---
label: hold_equivalent_seq_gfm
---
\ic(k+1) = \Phi\ic(k) + \gamma_\mathrm{c}\uc(k) + \gamma_\mathrm{g}\mathbf{u}_\mathrm{g+}(k) + \Phi\gamma_\mathrm{g}\mathbf{u}_\mathrm{g-}(k)
```

and the corresponding disturbance observer is

```{math}
---
label: sequence_observer_gfm
---
\hat{\mathbf{u}}_\mathrm{g+}(k) &= \hat{\mathbf{u}}_\mathrm{g+}(k-1) + k_+\left[\ic(k) - \hatic(k)\right] \\
\hat{\mathbf{u}}_\mathrm{g-}(k) &= \Phi^2\hat{\mathbf{u}}_\mathrm{g-}(k-1) + k_-\left[\ic(k) - \hatic(k)\right] \\
\hatic(k+1) &= \Phi\ic(k) + \gamma_\mathrm{c}\uc(k) + \gamma_\mathrm{g}\hat{\mathbf{u}}_\mathrm{g+}(k) + \Phi\gamma_\mathrm{g}\hat{\mathbf{u}}_\mathrm{g-}(k)
```

where the gains $k_+$ and $k_-$ place the two poles of the estimation-error dynamics at $\e^{s_1\Ts}$ and $\e^{s_2\Ts}$. The continuous-time poles $s_{1,2}$ in synchronous coordinates satisfy $(s + \jj\hatomegag)^2 + 2\zeta_\mathrm{o}\omega_\mathrm{o}(s + \jj\hatomegag) + \omega_\mathrm{o}^2 = 0$, i.e., the poles $s_{1,2} + \jj\hatomegag$ in stationary coordinates have the natural frequency $\omega_\mathrm{o}$ and the damping ratio $\zeta_\mathrm{o}$.

The converter current is separated into its quasi-static sequence components $\mathbf{i}_\mathrm{c+}$ and $\mathbf{i}_\mathrm{c-}$ by a complex first-order filter, whose coefficients are selected such that the separation is exact for both sequences in the periodic steady state. The quasi-static converter voltages of the sequences are

```{math}
---
label: quasi_static_seq_gfm
---
\hat{\mathbf{v}}_\mathrm{c+} &= \hat{\mathbf{u}}_\mathrm{g+} + \jj\hatomegag\hat L\mathbf{i}_\mathrm{c+} \\
\hat{\mathbf{v}}_\mathrm{c-} &= \hat{\mathbf{u}}_\mathrm{g-} - \jj\hatomegag\hat L\mathbf{i}_\mathrm{c-}
```

The positive-sequence active power $\hat p_\mathrm{g+} = (3/2)\RE\{\hat{\mathbf{u}}_\mathrm{g+}\mathbf{i}_\mathrm{c+}^*\}$ and the magnitude $|\hat{\mathbf{v}}_\mathrm{c+}|$ are controlled by a feedback law similar to {eq}`control_law_gfm`, while the negative-sequence feedback correction $-\jj k_\mathrm{n}\hat{\mathbf{v}}_\mathrm{c-}$ drives $\hat{\mathbf{v}}_\mathrm{c-}$ to zero, i.e., the negative-sequence converter voltage is suppressed. The feedback corrections are realized by transparent current control, where both sequence current references are scaled by a common factor such that the peak phase current does not exceed $i_\mathrm{max}$.

The active-power reference is limited, prioritizing the reactive and negative-sequence currents. The maximum active power $p_\mathrm{max}$ is obtained from

```{math}
---
label: power_limitation_seq_gfm
---
i_\mathrm{q+} &= \frac{\IM\{\mathbf{u}_\mathrm{c+}^\mathrm{ref}\mathbf{i}_\mathrm{c+}^*\}}{|\mathbf{u}_\mathrm{c+}^\mathrm{ref}|} \\
i_\mathrm{d,lim}^2 &= \left[\max\left(i_\mathrm{d,max} - |\mathbf{i}_\mathrm{c-}|, \, 0\right)\right]^2 - i_\mathrm{q+}^2 \\
\frac{\D p_\mathrm{max}}{\D t} &= \alpha_\mathrm{l}\left[\frac{3}{2} |\mathbf{u}_\mathrm{c+}^\mathrm{ref}| \sqrt{\max\left(i_\mathrm{d,lim}^2, \, 0\right)} - p_\mathrm{max}\right]
```

where $\mathbf{u}_\mathrm{c+}^\mathrm{ref}$ is the positive-sequence voltage reference, $i_\mathrm{d,max}$ is the maximum active current, and $\alpha_\mathrm{l}$ is the power-limitation bandwidth. The maximum active current should be chosen somewhat below the current limit $i_\mathrm{max}$, so that the current limit is not reached in steady state, e.g., $i_\mathrm{d,max} = 1.1$ p.u. when $i_\mathrm{max} = 1.3$ p.u. {cite}`Maa2026`. The limitation may also reduce the power in normal operation if the grid requires a large reactive current.

The computational and modulation delays are compensated for by advancing the angle of the positive-sequence voltage reference by $(3/2)\hatomegag\Ts$ and retarding that of the negative sequence by the same angle. This method is implemented in the {class}`motulator.grid.control.SequenceObserverBasedGridController` class and demonstrated in the example {doc}`/grid_examples/grid_forming/plot_13kva_do_gfm_negseq`.

## Dual-Voltage-Forming Mode

In the dual-voltage-forming mode, the DC-bus voltage and the converter voltage magnitude are controlled, without a cascaded DC-bus voltage controller {cite}`Mou2025`. In addition to the quasi-static converter voltage $\hatvc$, the disturbance power $p_\mathrm{dis} = p_\mathrm{ext} - \pg - (3/2)R|\ic|^2$ is estimated, where $p_\mathrm{ext}$ is the external power fed to the DC bus and the last term is the resistive losses (omitted in {cite}`Mou2025`). The estimate is obtained from the energy balance of the DC-bus capacitor and the inductor,

```{math}
---
label: disturbance_power_observer
---
\hat p_\mathrm{dis} = p_\mathrm{aux} + \alpha_\mathrm{o,dc}\left(\hatWdc + \frac{3}{4}\hat L |\ic|^2\right) \qquad
\frac{\D p_\mathrm{aux}}{\D t} = -\frac{3}{2\hat L}\RE\{\hatug \bar{\mathbf{e}}_\mathrm{c}^*\} - \alpha_\mathrm{o,dc}\hat p_\mathrm{dis}
```

where $p_\mathrm{aux}$ is an auxiliary power (the state of the observer), $\alpha_\mathrm{o,dc}$ is the observer bandwidth, $\hatWdc = \hatCdc\udc^2/2$ is the DC-bus energy, and $\bar{\mathbf{e}}_\mathrm{c} = \uc - \hatvc - \hat R\ic$ is the realized feedback correction, computed from the realized converter voltage $\uc$ of the ongoing sampling period. If the converter voltage is unknown, as with blocked gates, the grid power is modeled as constant, i.e., $\bar{\mathbf{e}}_\mathrm{c} = 0$ is used. The feedback correction of the control law is

```{math}
---
label: control_law_dvf
---
\mathbf{e}_\mathrm{c} = \mathbf{k}_\mathrm{d}\hat p_\mathrm{dis} - \mathbf{k}_\mathrm{w}\left(\Wdcref - \hatWdc\right) + \kV\left(\vcref - \hatabsvc\right)
```

where the complex gains $\mathbf{k}_\mathrm{d} = k_\mathrm{d}\hatvc/\hatabsvc$ and $\mathbf{k}_\mathrm{w} = k_\mathrm{w}\hatvc/\hatabsvc$, as well as $\kV$ in {eq}`gain_selection_gfm`, are aligned with the quasi-static converter voltage. The approximate closed-loop bandwidth of the DC-bus energy is $\alpha_\mathrm{dc} = k_\mathrm{w}/k_\mathrm{d}$. This control law equals the control law {eq}`control_law_gfm` of the grid-forming mode with the gain $\kp = k_\mathrm{d}$ and the active-power reference

```{math}
---
label: power_reference_dvf
---
\pgref = \hat p_\mathrm{dis} + \hatpg - \alpha_\mathrm{dc}(\Wdcref - \hatWdc)
```

where $\hat p_\mathrm{dis} + \hatpg$ is the estimated external power excluding the resistive losses: the disturbance observer provides the feedforward of the external power and the integral action. Since the active power is not controlled in a cascade, the DC-bus voltage control does not depend on the power-control dynamics, which vary with the grid strength.

The {class}`motulator.grid.control.DualVoltageFormingReferenceGenerator` class generates the current reference using {eq}`power_reference_dvf`, so the current and the active power are limited as in the grid-forming mode. The {class}`motulator.grid.control.DualDisturbanceObserver` class extends the disturbance observer with {eq}`disturbance_power_observer`, and it can be used in all the modes. Therefore, the mode can be changed during the operation also between the control of the active power and that of the DC-bus voltage. If the other modes use the PI controller {eq}`dc_voltage_ctrl`, its integral state follows the limited value of the power reference {eq}`power_reference_dvf` in the dual-voltage-forming mode.

Due to the integral action of the disturbance observer, the DC-bus voltage has no steady-state error if the grid frequency equals the nominal one. A deviation of the grid frequency causes a small steady-state error. The operation is demonstrated in the example {doc}`/drive_examples/grid_connection/plot_2kw_ipmsm_afe_dvf_cvc`, where the external power is fed by a motor drive.
