# Induction Machines

This document describes continuous-time induction machine models of the {mod}`motulator.drive.model` package.

(induction_machine)=

## Induction Machine Model

The induction machine model consists of the stator resistance, the magnetic model, and the rotor cage. In general coordinates rotating at $\omegac$ (see {ref}`coordinate-transformation`), the voltage equations are

```{math}
---
label: im_voltages
---
    \frac{\D\psis}{\D t} &= \us - \Rs\is - \jj\omegac\psis \\
    \frac{\D\psir}{\D t} &= \mathbf{u}_\mathrm{r} - \Rr\ir - \jj(\omegac - \omegam)\psir
```

where $\us$ is the stator voltage, $\is$ is the stator current, $\psis$ is the stator flux linkage, and $\Rs$ is the stator resistance. The rotor quantities are defined similarly. The rotor winding of a cage machine is short-circuited, i.e., the rotor voltage is $\mathbf{u}_\mathrm{r} = 0$. The deep-bar effect can be modeled by replacing the rotor resistance $\Rr$ with the cage impedance, see {ref}`im_cage_impedance`. The electrical angular speed of the rotor is $\omegam = \np \omegaM$, where $\omegaM$ is the mechanical angular speed of the rotor and $\np$ is the number of pole pairs.

The magnetic model gives the stator and rotor currents as functions of the stator and rotor flux linkages, see {ref}`im_magnetic_model`. Without spatial harmonics, the electromagnetic torque is

```{math}
---
label: im_torque
---
    \tauM = \frac{3\np}{2}\IM \left\{\is \psis^* \right\}
```

where the star operator denotes the complex conjugate.

The model is implemented in the {class}`motulator.drive.model.InductionMachine` class in rotor coordinates ($\omegac = \omegam$), in which the cage impedance is time invariant and the magnetic model can depend on the electrical rotor angle $\thetam$, whose state equation is $\D\thetam/\D t = \omegam$. [Figure 1](fig:im_block) shows the block diagram of the model in these coordinates. Since the machine is fed and observed from stator coordinates, the stator voltage and the stator current are transformed accordingly, in the same way as in the synchronous machine model, see [Figure 3](fig:sm_block_stat) in {ref}`synchronous_machine`.

```{figure} ../figs/im_block.svg
---
name: fig:im_block
class: only-light
width: 100%
align: center
alt: Block diagram of an induction machine model
---
*Figure 1:* Block diagram of the induction machine model in rotor coordinates. The magnetic model gives the currents and the torque, and it depends on the angle $\thetam$ only if spatial harmonics are modeled. The cage impedance $Z_\mathrm{c}(s)$ reduces to the rotor resistance $\Rr$, if the deep-bar effect is omitted.
```

```{figure} ../figs/im_block.svg
---
class: invert-colors-dark only-dark
width: 100%
align: center
alt: Block diagram of an induction machine model
---
*Figure 1:* Block diagram of the induction machine model in rotor coordinates. The magnetic model gives the currents and the torque, and it depends on the angle $\thetam$ only if spatial harmonics are modeled. The cage impedance $Z_\mathrm{c}(s)$ reduces to the rotor resistance $\Rr$, if the deep-bar effect is omitted.
```

The rotor quantities can be scaled freely, since the rotor of a cage machine has no terminals. The class uses the scaling of its parameters, e.g., the rotor quantities are those of the inverse-Γ model if the inverse-Γ parameters are used.

(im_magnetic_model)=

## Magnetic Model

### Γ Model

[Figure 2](fig:im_gamma) shows the Γ-equivalent circuit model of an induction machine, which readily extends to include the main-flux saturation {cite}`Sle1989`. Its parameters are defined in the {class}`motulator.drive.model.InductionMachinePars` class.

```{figure} ../figs/im_gamma.svg
---
name: fig:im_gamma
class: only-light
width: 100%
align: center
alt: Gamma-model of an induction machine
---
*Figure 2:* Γ model of an induction machine in stator coordinates (denoted by the superscript s). The stator inductance can be parametrized to be a nonlinear function of the stator flux magnitude, $\Ls = \Ls(\abspsis)$.
```

```{figure} ../figs/im_gamma.svg
---
class: invert-colors-dark only-dark
width: 100%
align: center
alt: Gamma-model of an induction machine
---
*Figure 2:* Γ model of an induction machine in stator coordinates (denoted by the superscript s). The stator inductance can be parametrized to be a nonlinear function of the stator flux magnitude, $\Ls = \Ls(\abspsis)$.
```

The stator and rotor currents, respectively, are

```{math}
---
label: im_currents
---
    \is &= \frac{\psis - \gamma\psir}{\gamma L_\ell} \\
    \ir &= \frac{\psir - \psis}{L_\ell}
```

where $\Ls$ is the stator inductance, $L_\ell$ is the leakage inductance, and $\gamma$ is the magnetic coupling factor

```{math}
---
label: gamma_factor
---
    \gamma = \frac{\Ls}{\Ls + L_\ell}
```

The main-flux saturation is modeled using a nonlinear stator inductance $\Ls = \Ls(\abspsis)$ where $\abspsis = |\psis|$ {cite}`Sle1989, Qu2012`. The saturable stator inductance can be unambiguously characterized using simple no-load tests. It also properly takes into account the effect of the load variations on the saturation state. Notice that the nonlinear stator inductance only appears in {eq}`gamma_factor`. See also examples {doc}`/drive_examples/current_vector/plot_2kw_im_sat_cvc` and {doc}`/drive_examples/flux_vector/plot_2kw_im_sat_fvc`.

### Inverse-Γ Model

[Figure 3](fig:im_inv_gamma) shows the inverse-Γ model of an induction machine. This model is commonly used in control applications for more straightforward implementation. Its constant parameters are defined in the {class}`motulator.drive.model.InductionMachineInvGammaPars` class, which can be used both in control methods and to parametrize the {class}`motulator.drive.model.InductionMachine` model.

```{figure} ../figs/im_inv_gamma.svg
---
name: fig:im_inv_gamma
class: only-light
width: 100%
align: center
alt: Inverse-Gamma model of an induction machine
---
*Figure 3:* Inverse-Γ model of an induction machine in stator coordinates.
```

```{figure} ../figs/im_inv_gamma.svg
---
class: invert-colors-dark only-dark
width: 100%
align: center
alt: Inverse-Gamma model of an induction machine
---
*Figure 3:* Inverse-Γ model of an induction machine in stator coordinates.
```

The stator and rotor flux linkages, respectively, are

```{math}
---
label: im_inv_gamma_fluxes
---
    \psis &= \Lsgm\is + \psiR \\
    \psiR &= \LM(\is + \iR)
```

where $\Lsgm$ is the leakage inductance and $\LM$ is the magnetizing inductance. The rotor flux linkage $\psiR = \gamma\psir$ and the rotor current $\iR = \ir/\gamma$ are scaled with respect to the Γ model, and the rotor resistance is $\RR$. If the magnetic saturation is omitted, the inverse-Γ model is mathematically identical to the Γ model {cite}`Sle1989`. The parameters can be transformed as

```{math}
---
label: gamma_to_inv_gamma
---
    \Lsgm = \gamma L_\ell \qquad
    \LM = \gamma\Ls \qquad
    \RR = \gamma^2 \Rr
```

where $\gamma$ is defined in {eq}`gamma_factor`.

Using the stator flux linkage and the stator current as state variables, the state-space form becomes

```{math}
---
label: im_inv_gamma_ss
---
    \frac{\D \psis}{\D t} &= \us - \Rs\is - \jj\omegac\psis \\
    \Lsgm\frac{\D \is}{\D t} &= \us - (\Rs + \RR + \jj\omegac \Lsgm)\is
    + \left(\alpha - \jj\omegam\right)\psiR \\
    \psiR &= \psis - \Lsgm\is
```

where $\alpha = \RR/\LM$ is the inverse rotor time constant.

### General Magnetic Model

In general, the magnetic model is a current map, i.e., a map from the flux linkages to the currents. The map is lossless if the currents are the gradient of the field energy with respect to the flux linkages, i.e.,

```{math}
---
label: im_energy
---
    \is &= \frac{\partial W}{\partial \psi_\mathrm{sd}} + \jj\frac{\partial W}{\partial \psi_\mathrm{sq}} \\
    \ir &= \frac{\partial W}{\partial \psi_\mathrm{rd}} + \jj\frac{\partial W}{\partial \psi_\mathrm{rq}}
```

where $W$ is the field energy multiplied by 2/3 and the components of the flux linkages are defined by $\psis = \psi_\mathrm{sd} + \jj\psi_\mathrm{sq}$ and $\psir = \psi_\mathrm{rd} + \jj\psi_\mathrm{rq}$. Without spatial harmonics, $W$ depends only on the magnitudes of the flux linkages and on the angle between them. As an example, the Γ model with constant inductances corresponds to

```{math}
---
label: im_energy_gamma
---
    W = \frac{|\psis|^2}{2\Ls} + \frac{|\psir - \psis|^2}{2L_\ell}
```

A current map can be given as a function using the {class}`motulator.drive.model.SaturatedInductionMachinePars` class, e.g., for modeling the saturation of the leakage flux or the mutual saturation between the main flux and the leakage flux {cite}`Tuo2010`. With spatial harmonics (e.g., due to the slots), $W$ in rotor coordinates also depends on the electrical rotor angle $\thetam$, and the torque is

```{math}
---
label: im_torque_harmonics
---
    \tauM = \frac{3\np}{2}\left(\IM \left\{\is \psis^* \right\} - \frac{\partial W}{\partial \thetam}\right)
```

Such a map, including the torque, can be given using the {class}`motulator.drive.model.SpatialSaturatedInductionMachinePars` class.

(im_hybrid_map)=

### Hybrid Map

The control methods take the machine parameters in the same classes as the machine model: {class}`motulator.drive.model.InductionMachineInvGammaPars`, {class}`motulator.drive.model.InductionMachinePars`, or {class}`motulator.drive.model.SaturatedInductionMachinePars`. No separate model is needed for control. From the parameters, the control methods compute the stator flux linkage and the rotor current as functions of the stator current and the rotor flux linkage. This relation is called the hybrid map, after the hybrid parameters of two-port networks, which also mix the voltages and currents of the two ports. The hybrid map plays the role of the flux map of a synchronous machine: the control methods evaluate it at the measured stator current and at the estimated rotor flux linkage, which changes slowly compared with the stator current. For the inverse-Γ model, the hybrid map is

```{math}
---
label: im_hybrid_inv_gamma
---
    \psis &= \Lsgm\is + \psiR \\
    \iR &= \frac{\psiR}{\LM} - \is
```

For the Γ model with the main-flux saturation, the stator flux linkage follows from

```{math}
---
label: im_hybrid_gamma
---
    \left[1 + \frac{L_\ell}{\Ls(\abspsis)}\right]\psis = \psir + L_\ell\is
```

i.e., it is parallel to $\psir + L_\ell\is$, and its magnitude $\abspsis$ is solved from the magnitudes of both sides. For a general current map, the hybrid map is solved iteratively. The hybrid map and its partial derivatives are provided by the parameter classes, see {class}`motulator.drive.control.im.BaseInductionMachineControlPars`.

(im_inv_gamma_op)=

### Inverse-Γ Parameters at an Operating Point

The reference generation and the default observer gains use the inverse-Γ parameters at the operating point. In the Γ model, the rotor flux linkage is $\psir = \Ls\is + L_\mathrm{r}\ir$, where $L_\mathrm{r} = \Ls + L_\ell$ is the rotor self-inductance. Solving it for $\ir$ and substituting into $\psis = \psir - L_\ell\ir$ gives the hybrid map in the form

```{math}
---
label: im_hybrid_chord
---
    \psis &= \Lsgm\is + k\psir \\
    \ir &= \frac{\psir}{L_\mathrm{r}} - k\is
```

where $k = \Ls/L_\mathrm{r} = \gamma$ and $\Lsgm = \gamma L_\ell$, also with the main-flux saturation $\Ls = \Ls(\abspsis)$. More generally, if the model is lossless and has neither spatial harmonics nor a preferred direction of rotation, the field energy depends only on the magnitudes of the flux linkages and on their dot product. Its gradients {eq}`im_energy` then give the currents as real linear combinations of the flux linkages, in which the coefficient of $\psir$ in $\is$ equals that of $\psis$ in $\ir$, and the hybrid map takes the form {eq}`im_hybrid_chord` with real coefficients $\Lsgm$, $k$, and $L_\mathrm{r}$ that depend on the operating point. At each operating point, the quantities are thus related as in the inverse-Γ model with the rotor flux linkage $\psiR = k\psir$ and the magnetizing inductance $\LM = k^2 L_\mathrm{r}$. This form is exact, but the control methods obtain its coefficients from the partial derivatives of the hybrid map, which give them exactly at no load and approximately under load.

(im_cage_impedance)=

## Cage Impedance

Due to the eddy currents in the rotor bars, the rotor resistance increases and the rotor leakage inductance decreases with the frequency of the rotor current (deep-bar effect). This effect can be modeled by replacing the rotor resistance with the cage impedance {cite}`Mol2020`

```{math}
---
label: im_cage
---
    Z_\mathrm{c}(s) = R_0 + \cfrac{1}{\cfrac{1}{sL_0} + \cfrac{1}{R_1 + \cfrac{1}{\cfrac{1}{sL_1} + \cdots}}}
```

in rotor coordinates, i.e., a ladder circuit of series resistances and shunt inductances, terminated with the last resistance, as shown in [Figure 4](fig:im_cage). Hence, $R_0$ is the DC resistance and $L_0$ is the DC inductance of the cage. The rotor voltage equation in {eq}`im_voltages` then becomes

```{math}
---
label: im_cage_voltage
---
    \frac{\D\psir}{\D t} = \mathbf{u}_\mathrm{r} - Z_\mathrm{c}(s)\ir
```

in rotor coordinates ($\omegac = \omegam$), where $s$ is the differential operator. The flux linkages of the inductances are additional state variables.

```{figure} ../figs/im_cage.svg
---
name: fig:im_cage
class: only-light
width: 100%
align: center
alt: Cage impedance as a ladder circuit
---
*Figure 4:* Cage impedance $Z_\mathrm{c}(s)$ as a ladder circuit of the order $N$.
```

```{figure} ../figs/im_cage.svg
---
class: invert-colors-dark only-dark
width: 100%
align: center
alt: Cage impedance as a ladder circuit
---
*Figure 4:* Cage impedance $Z_\mathrm{c}(s)$ as a ladder circuit of the order $N$.
```

For rectangular rotor bars, the elements are {cite}`Mol2020`

```{math}
---
label: im_cage_elements
---
    R_n = (4n + 1)R_0 \qquad
    L_n = \frac{3L_0}{4n + 3}
```

The cage impedance is defined in the {class}`motulator.drive.model.CageImpedance` class, which can be given as the rotor resistance to the Γ-model parameters and to the general magnetic model classes. See also the example {doc}`/drive_examples/grid_connection/plot_6kw_im_deep_bars_dol`.

The control methods use the same cage impedance. The flux observer uses its equivalent Foster form

```{math}
---
label: im_cage_foster
---
    Z_\mathrm{c}(s) = R_0 + \sum_{n=1}^{N} \frac{sL_n' R_n'}{R_n' + sL_n'}
```

i.e., the DC resistance in series with the parallel connections of the resistances $R_n'$ and the inductances $L_n'$, whose flux linkages are decoupled state variables. The inductances $L_n'$ sum up to $L_0$. The inverse-Γ parameters at the operating point use the low-frequency equivalent $Z_\mathrm{c}(s) \approx R_0 + sL_0$, i.e., the DC inductance of the cage adds to the rotor side of the magnetic model.

(im_core_losses)=

## Core Losses

Eddy-current core losses can be optionally modeled by means of a constant core-loss conductance $\Gc$, connected between the stator resistance and the magnetic model, i.e., in parallel with the stator inductance in the Γ model {cite}`Qu2012`. In this case, the current given by the magnetic model is denoted by $\isp$ and the stator current becomes

```{math}
---
label: im_core_loss
---
    \is = \isp + \Gc(\us - \Rs\is) = \frac{\isp + \Gc\us}{1 + \Gc\Rs}
```

where $\us - \Rs\is$ is the voltage across the core-loss conductance. The corresponding core losses are $(3/2)\Gc|\us - \Rs\is|^2$. Notice that the torque is produced by the current $\isp$, i.e., the core-loss current does not contribute to the torque. By default, $\Gc = 0$, i.e., the core losses are omitted.

```{note}
For notational simplicity, $\Gc = 0$ is assumed elsewhere in this documentation, i.e., $\is = \isp$. Otherwise, the magnetic model and the expressions derived from it hold as such, if the current $\isp$ is used in place of $\is$.
```

(im_flux_torque_dynamics)=

## Flux and Torque Dynamics

Without spatial harmonics, the flux and torque dynamics can be written in the same form as for synchronous machines, compare {eq}`sm_flux_torque` in {ref}`synchronous_machine`,

```{math}
---
label: im_flux_torque
---
    \frac{\D \abspsis}{\D t} &= \frac{1}{\abspsis} \RE \{\left[\us - \Rs \is - \jj\omegas\psis\right] \psis^*\} \\
    \frac{\D\tauM}{\D t} &= \frac{3 \np}{2} \IM \{\left[\us - \Rs \is - \jj\omegas\psis\right] \iaux^*\}
```

where $\abspsis = |\psis|$ is the flux magnitude and $\iaux$ is the auxiliary current. It is given by {eq}`sm_mtpv_aux`, where the incremental inverse inductances are the partial derivatives of the stator current with respect to the stator flux linkage at a constant rotor flux linkage. In this documentation, the angular frequency

```{math}
---
label: im_omegas
---
    \omegas = \omegam + \omegar
```

is referred to as the stator angular frequency, where $\omegar$ is the slip angular frequency. In rotor coordinates, the rotor flux linkage changes at the rate $-\mathbf{u}_\mathrm{c}$, where $\mathbf{u}_\mathrm{c}$ is the voltage across the cage impedance ($\mathbf{u}_\mathrm{c} = \Rr\ir$ without the deep-bar effect). The slip angular frequency is defined as the angular speed at which a rotation of the rotor flux linkage relative to the rotor would change the torque at the same rate as the cage voltage does, both at a constant stator flux linkage. With this definition, the torque dynamics take the form {eq}`im_flux_torque`, and in the steady state, $\omegar$ is the angular frequency of the rotor currents. The control methods compute $\omegar$ from the partial derivatives of the hybrid map. These definitions do not depend on the coordinate system, and they also hold in transient states.

For the Γ model, the torque is $\tauM = (3\np/2)\IM\{\psis\psir^*\}/L_\ell$, which does not depend on the stator inductance. The auxiliary current is $\iaux = \psir/L_\ell$, and the slip angular frequency becomes {cite}`Tii2025b`

```{math}
---
label: im_slip_gamma
---
    \omegar = \frac{\omegarb \IM\{\psis\psir^*\}}{\RE\{\psis\psir^*\}}
```

where $\omegarb = \Rr/L_\ell$ is the breakdown slip angular frequency. These expressions hold also with the main-flux saturation, $\Ls = \Ls(\abspsis)$. They can be transformed to the inverse-Γ form by substituting $\psir = \psiR/\gamma$, $L_\ell = \Lsgm/\gamma$, and $\Rr = \RR/\gamma^2$.

```{note}
Substituting $\omegar = \omegarb$ in {eq}`im_slip_gamma` yields the breakdown condition $\IM\{\psis\psir^*\} = \RE\{\psis\psir^*\}$. Applying this condition in the Γ model and assuming the steady state results in the breakdown torque expression

\begin{equation}
    \tau_\mathrm{b} = \frac{3\np}{2} \frac{\abspsis^2}{2 L_\ell}
\end{equation}
```
