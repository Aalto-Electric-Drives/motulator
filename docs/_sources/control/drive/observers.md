# Observers

Observers estimate the internal state of electrical machines. We first present a generic rotor speed observer used in both induction and synchronous machine drives (both sensored and sensorless). Then, we describe the flux observer designs for induction and synchronous machines. These designs cover both sensored and sensorless drives and account for magnetic saturation.

## Speed Observer

The rotor speed observer described below is available in the {class}`motulator.drive.control.im.SpeedObserver` and {class}`motulator.drive.control.sm.SpeedObserver` classes for induction machines and synchronous machines, respectively.

The rotor speed can be estimated (or filtered in sensored drives) using a disturbance observer structure {cite}`Fra1998`. The starting point is the mechanical model \[see {eq}`mech_stiff` in {doc}`/model/drive/mechanics`\], in which the load torque is considered as a quasi-constant disturbance. The resulting speed observer is

```{math}
---
label: speed_obs
---
    \frac{\D \hatomegaM}{\D t} &= \frac{1}{\hat{J}}(\hattauM - \hattauL) + \koomega \varepsilon \\
    \frac{\D\hattauL}{\D t} &= -\kotau\varepsilon
```

where $\hatomegaM$ is the estimated (or filtered in sensored drives) speed, $\hattauM$ is the electromagnetic torque estimate, $\hattauL$ is the load torque estimate, and $\koomega$ and $\kotau$ are the observer gains. The error signal $\varepsilon$ depends on the machine type and on whether the drive is sensored or sensorless, as described below. In induction machines, it is based on the speed estimation error, and in synchronous machines, on the position estimation error.

As a special case, setting $\hat{J} = \infty$ and $\kotau = 0$ yields the commonly used reduced-order estimator {cite}`Har2001`

```{math}
---
label: speed_obs_ro
---
    \frac{\D \hatomegaM}{\D t} = \koomega \varepsilon
```

which corresponds to a low-pass filter of the true speed. The full-order observer {eq}`speed_obs` uses the mechanical model to avoid the lag inherent in such filtering. Clearly, the inertia estimate $\hat{J}$ can be safely overestimated.

The observer structure {eq}`speed_obs` was originally proposed for sensored servo drives {cite}`Lor1991` and for signal-injection methods {cite}`Kim2003`. We use it also in model-based sensorless control, where the error signal comes from the flux observer instead of a measured speed or position.

The speed observer is updated using the forward Euler method. To place the poles of the ideal sensored estimation-error dynamics at $z = \e^{-\alphao\Ts}$, the pole $\alphao$ is replaced with $(1 - \e^{-\alphao\Ts})/\Ts$ in the gain formulas below.

## For Induction Machines

In induction machine drives, the flux linkages and torque are estimated. In sensorless drives, the rotor speed is also estimated. Sensored and sensorless reduced-order observer designs {cite}`Ver1988,Har2001,Hin2010` are available in the {class}`motulator.drive.control.im.FluxObserver` and {class}`motulator.drive.control.im.SpeedFluxObserver` classes.

### Machine Model

The observer uses the machine model with the hybrid map, see {ref}`im_hybrid_map` in {doc}`/model/drive/induction_machine`. In a coordinate system rotating at the angular speed $\omegac$, the voltage equations are

```{math}
---
label: im_model_obs
---
    \frac{\D \psis}{\D t} &= \us - \Rs\is - \jj\omegac\psis \\
    \frac{\D \psir}{\D t} &= -\mathbf{u}_\mathrm{c} - \jj(\omegac - \omegam)\psir
```

where $\mathbf{u}_\mathrm{c}$ is the voltage across the cage impedance, $\mathbf{u}_\mathrm{c} = \Rr\ir$ without the deep-bar effect. The stator flux linkage $\psis$ and the rotor current $\ir$ are given by the hybrid map as functions of the stator current $\is$ and the rotor flux linkage $\psir$. The torque is $\tauM = (3\np/2)\IM\{\is \psis^*\}$. For the inverse-Γ model {eq}`im_hybrid_inv_gamma`, the rotor voltage equation becomes

```{math}
---
label: im_model_obs_inv_gamma
---
    \frac{\D \psiR}{\D t} = \RR\is - \left[\alpha + \jj(\omegac - \omegam)\right]\psiR
```

where $\alpha = \RR/\LM$.

### Flux Observer

A reduced-order observer is implemented in the {class}`motulator.drive.control.im.FluxObserver` class. Based on {eq}`im_model_obs`, the observer is formulated as

```{math}
---
label: im_obs
---
    \frac{\D \hatpsir}{\D t} = \mathbf{v}_\mathrm{v} + \koa\eo + \kob\eo^*
```

where $\mathbf{v}_\mathrm{v}$ is the rate of change of the rotor flux linkage according to the voltage model, i.e., the rate at which the rotor flux linkage changes when the stator flux linkage, given by the hybrid map at the measured stator current, follows the stator voltage equation. The realized voltage estimate $\us$ is obtained from the PWM algorithm, $\koa$ and $\kob$ are complex gains, the estimates are marked with the hat, and $^*$ marks the complex conjugate. The stator flux estimate $\hatpsis$ and the rotor current estimate are given by the hybrid map. The estimation error is

```{math}
---
label: im_eo
---
    \eo = \mathbf{v}_\mathrm{c} - \mathbf{v}_\mathrm{v}
```

where $\mathbf{v}_\mathrm{c} = -\hat{\mathbf{u}}_\mathrm{c} - \jj(\omegac - \hatomegam)\hatpsir$ is the rate of change of the rotor flux linkage according to the current model. Hence, $\koa = 1$ and $\kob = 0$ give the current model, and $\koa = \kob = 0$ give the voltage model. Furthermore, $\hatomegam = \np\hatomegaM$ represents the filtered rotor speed in sensored drives and estimated rotor speed in sensorless drives. In observer-based V/Hz control {cite}`Tii2025b`, the speed estimate is replaced with the (rate-limited) speed reference, $\hatomegam = \omegamref$, see {doc}`/control/drive/vhz_ctrl`. The torque estimate is given by

```{math}
---
label: im_obs_tauM
---
    \hattauM = \frac{3\np}{2}\IM\left\{\is \hatpsis^* \right\}
```

For the inverse-Γ model, the stator flux estimate is $\hatpsis = \hatpsiR + \hatLsgm\is$, and the observer {eq}`im_obs` equals

```{math}
---
label: im_obs_inv_gamma
---
    \frac{\D \hatpsis}{\D t} &= \us - \hatRs\is - \jj\omegac\hatpsis + \koa\eo + \kob\eo^* \\
    \eo &= \hatLsgm\frac{\D \is}{\D t} - \us + \left(\hatRsgm + \jj\omegac\hatLsgm\right)\is - \left(\hatalpha - \jj\hatomegam\right)\hatpsiR
```

where $\hatRsgm = \hatRs + \hatRR$. Note that the derivative of the stator current in {eq}`im_obs_inv_gamma` is integrated, i.e., the noise is not amplified.

The magnetic saturation and the deep-bar effect are taken into account as modeled in the machine parameters, e.g., by the {class}`motulator.drive.model.InductionMachinePars` and {class}`motulator.drive.model.SaturatedInductionMachinePars` classes. The observer is implemented in discrete time. Its estimation error is the difference between the rotor flux linkages predicted by the current model and the voltage model over the sampling period, and the branches of the Foster form {eq}`im_cage_foster` of the cage impedance are predicted exactly.

```{note}
The angular speed $\omegac$ of the controller coordinate system can be arbitrarily selected. In the {class}`motulator.drive.control.im.FluxObserver` class, it is set to $\omegac = \hatomegam + \hatomegar$, where the slip angular frequency is defined in {ref}`im_flux_torque_dynamics`. This choice allows simple discretization since the DC quantities are estimated in the steady state. Estimated rotor coordinates $\omegac = \hatomegam$ could also be used, but using $\omegac = 0$ would require a more complex discretization.
```

```{note}
Real-valued column vectors and the corresponding $2\times 2$ gain matrix were used in {cite}`Hin2010`. The complex form in {eq}`im_obs` has the same degrees of freedom.
```

(im_obs_analysis)=

#### Gain Analysis and Selection

The gains are designed using the inverse-Γ model. The estimation-error dynamics are obtained by subtracting {eq}`im_obs_inv_gamma` from {eq}`im_inv_gamma_ss`. The resulting system is linearized for analysis and gain selection purposes. Assuming accurate parameter estimates, linearized estimation-error dynamics are {cite}`Hin2010`

```{math}
---
label: tilde_psis
---
    \frac{\D \Delta\tildepsis}{\D t} = -\koa \Delta \eo - \kob \Delta \eo^* - \jj\omegaso \Delta\tildepsis
```

where $\Delta$ marks the small-signal quantities, the subscript 0 marks the operating-point quantities, $\tildepsis = \psis - \hatpsis$ is the estimation error, and $\omegaso$ is the stator angular frequency. The linearized estimation error is

```{math}
---
label: eo_lin
---
    \Delta\eo = \left(\alpha - \jj\omegamo \right)\Delta\tildepsis - \jj\psiRo\Delta\tildeomegam
```

Notice that the rotor flux estimation error is $\Delta\tildepsiR = \Delta\tildepsis$.

##### Sensored Drives

In sensored drives, $\Delta\tildeomegam$ is decoupled from the flux estimation. Consequently, this external disturbance can be omitted in the analysis, $\Delta\tildeomegam = 0$. Thus, the gain $\kob = 0$ can be used. Under these assumptions, the estimation-error dynamics {eq}`tilde_psis` reduce to {cite}`Ver1988`

```{math}
---
label: im_tilde_psis_sensored
---
    \frac{\D \Delta\tildepsis}{\D t} = -\left[\koa \left(\alpha - \jj\omegamo \right) + \jj\omegaso \right]\Delta\tildepsis
```

The closed-loop pole can be arbitrarily placed via the gain $\koa$. The default gains for sensored drives are

```{math}
---
label: k1_sensored
---
    \koa = 1 + \frac{g |\omegam|}{\hatalpha - \jj\omegam} \qquad
    \kob = 0
```

where $g$ is a unitless positive design parameter, $g = 0.2$ by default. In this and the following gains, the observer uses the inverse rotor time constant $\hatalpha = \hatRR/\hatLM$ of the inverse-Γ parameters at the operating point, see {ref}`im_inv_gamma_op`. The corresponding pole is located at $s = -\alpha - g |\omegamo| - \jj\omegaro$, where $\omegaro = \omegaso - \omegamo$ is the slip angular frequency.

```{note}
As a special case, $\koa = 0$ yields the voltage model. As another special case, the current model is obtained choosing $\koa = 1$.
```

(im_obs_sensorless)=

##### Sensorless Drives

In sensorless drives, the rotor speed estimate $\hatomegam$ is canceled out from the observer equations by choosing {cite}`Hin2010`

```{math}
---
label: inherently
---
    \kob = \frac{\hatpsiR}{\hatpsiR^*} \koa
```

With this choice, the linearized estimation-error dynamics in {eq}`tilde_psis` become

```{math}
---
label: tilde_psis_sensorless
---
    \frac{\D}{\D t} \begin{bmatrix} \Delta\tildepsisd \\ \Delta\tildepsisq \end{bmatrix} = \begin{bmatrix} -2\kd\alpha & -2\kd\omegamo + \omegaso \\ -2\kq\alpha - \omegaso & -2\kq\omegamo
    \end{bmatrix}
    \begin{bmatrix} \Delta\tildepsisd \\ \Delta\tildepsisq \end{bmatrix}
```

where the gain components correspond to $\koa = \kd + \jj \kq$. The attenuation $\sigma$ can be assigned by choosing

```{math}
---
label: k1_sensorless
---
    \koa = \frac{\sigma}{\hat \alpha - \jj\hatomegam}
```

which results in the characteristic polynomial $D(s) = s^2 + 2\sigma s + \omegaso^2$. In the default tuning, the attenuation is scheduled as $\sigma = \hat \alpha/2 + \zeta_\infty|\hatomegam|$, where $\zeta_\infty$ is the desired damping ratio at high speeds, $\zeta_\infty = 0.2$ by default. At zero stator frequency $\omegaso = 0$, the poles are located at $s = 0$ and $s = -2\sigma$, i.e., at $s = -\alpha$ at standstill, which allows stable magnetizing and starting the machine. [Figure 1](fig:poles) shows the corresponding pole placement example.

```{figure} ../figs/poles.svg
---
name: fig:poles
class: invert-colors-dark
width: 100%
align: center
alt: Pole placement example in sensorless drives
---
*Figure 1:* Example pole placement of the sensorless observer.
```

### Speed and Flux Observer

To estimate the rotor speed, the flux observer {eq}`im_obs` is extended with the speed observer {eq}`speed_obs` in the {class}`motulator.drive.control.im.SpeedFluxObserver` class. The speed error signal is

```{math}
---
label: im_obs_eps_weighted
---
    \varepsilon = h \varepsilon_\mathrm{ext} - \frac{1 - h}{\np}\IM\left\{ \frac{\eo}{\hatpsiR} \right\}
```

where $\varepsilon_\mathrm{ext}$ is an externally supplied error signal and $h \in [0, 1]$ is its weight, analogously to the synchronous-machine observer {eq}`sm_obs_eps`. Setting $h = 0$ gives sensorless operation, where the reduced-order speed observer {eq}`speed_obs_ro` becomes essentially the same as the conventional slip-relation-based estimator with a first-order low-pass filter {cite}`Hin2010`. In sensored drives, $h = 1$ is used together with

```{math}
---
label: im_obs_eps_sensored
---
    \varepsilon_\mathrm{ext} = \omegaMmeas - \hatomegaM
```

where $\omegaMmeas$ is the measured speed, filtered by the speed observer to reduce noise (e.g., quantization noise from an incremental encoder). The gain {eq}`inherently`, which decouples the speed estimation from the flux estimation, is scheduled with the same weight,

```{math}
---
label: im_k2_weighted
---
    \kob = (1 - h)\frac{\hatpsiR}{\hatpsiR^*} \koa
```

reducing to {eq}`inherently` for $h = 0$ and to $\kob = 0$ for $h = 1$.

#### Gain Analysis and Selection

The flux observer gain {eq}`inherently` decouples the rotor speed estimation from the flux estimation. Therefore, the speed estimation dynamics can be analyzed separately. Assuming an ideal measurement ($\omegaMmeas = \omegaM$) in the sensored case, the estimation dynamics are identical for both sensored and sensorless drives.

For the observer {eq}`speed_obs`, the linearized estimation dynamics are

```{math}
---
label: im_speed_obs_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} = \frac{(J/\hat{J})s^2 + \koomega s + \kotau/\hat{J}}{s^2 + \koomega s + \kotau/\hat{J}}
```

where the stiff mechanical model is assumed in the derivation. The critically damped design is obtained by setting $\koomega = 2\alphao$ and $\kotau = \alphao^2 \hat{J}$, where $\alphao$ is the desired pole location.

As a special case of {eq}`speed_obs`, setting $\hat{J} = \infty$ and $\kotau = 0$ yields {eq}`speed_obs_ro`. This reduced-order estimator gives the first-order estimation dynamics

```{math}
---
label: im_speed_obs_ro_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} = \frac{\koomega}{s + \koomega}
```

The gain $\koomega = \alphao$ determines the speed-estimation bandwidth.

### Stator Resistance Adaptation

In sensorless drives, the stator resistance estimate can be adapted {cite}`Hin2010`. The adaptation law is

```{math}
---
label: im_obs_rs_adapt
---
    \frac{\D\hatRs}{\D t} = \kappa\hatLM\RE\left\{\frac{\eo}{\hatpsiR}\right\}
```

where $\kappa$ is the adaptation rate and $\hatLM$ is the magnetizing inductance of the inverse-Γ parameters at the operating point. The law uses the component of the estimation error along the rotor flux estimate, while the perpendicular component drives the speed estimation in {eq}`im_obs_eps_weighted`. The adaptation rate is weighted by $1 - h$, i.e., the adaptation is used in sensorless operation only. The vector controllers hold the estimate while the rotor flux is below half of its value at no load at the nominal stator flux, e.g., at the start, since the error signal is unreliable at a low flux.

Assuming accurate parameter estimates other than $\hatRs$, the linearized dynamics of the rotor flux and stator resistance estimation errors have the characteristic polynomial {cite}`Hin2010`

```{math}
---
label: im_obs_rs_poly
---
    D(s) = s^3 + (b - \kappa)s^2 + \left(c - \frac{\kappa A}{\alpha}\right)s - 2\kappa\omegaso\omegaro
```

where $A = \alpha^2 + \omegamo\omegaro$, and $b$ and $c$ are the coefficients of the characteristic polynomial $s^2 + bs + c$ of the observer without the adaptation, e.g., $b = 2\sigma$ and $c = \omegaso^2$ for the gain {eq}`k1_sensorless`. According to the Routh–Hurwitz criterion, these dynamics are stable if

```{math}
---
label: im_obs_rs_stability
---
    \kappa\omegaso\omegaro < 0 \qquad
    \kappa < b \qquad
    A\kappa^2 + B\kappa + C > 0
```

where $B = \alpha(2\omegaso\omegaro - c) - bA$ and $C = \alpha bc$. Hence, the adaptation rate has to be negative if $\omegaso\omegaro > 0$ (the motoring and plugging modes) and positive if $\omegaso\omegaro < 0$ (the regenerating mode). Similarly to {cite}`Hin2010`, its magnitude is selected as

```{math}
---
label: im_obs_rs_rate
---
    |\kappa| = k_\mathrm{R}\left(1 - \frac{|\hatomegas|}{\omega_\mathrm{D}}\right)|\hatomegar|
```

for $|\hatomegas| < \omega_\mathrm{D}$ and $\kappa = 0$ otherwise, where $k_\mathrm{R}$ is a unitless positive design parameter, $k_\mathrm{R} = 0.25$ by default, and $\omega_\mathrm{D} = 2\pi\cdot 12.5$ rad/s by default. The adaptation thus fades out near no load and at higher stator frequencies, where the signal-to-noise ratio is poor {cite}`Hin2010`. Furthermore, $|\kappa|$ is limited to $r$ times the stability limit, i.e., the magnitude of the nearest root of the quadratic in {eq}`im_obs_rs_stability` with the sign of $\kappa$ (if any), where $0 < r < 1$ sets the stability margin, $r = 0.2$ by default {cite}`Hin2010`. For a stable observer, $b > 0$ and $c > 0$, so the quadratic is positive at $\kappa = 0$. In the regenerating mode, it is negative at $\kappa = b$. Hence, the limited rate fulfills all the stability conditions. The conditions are evaluated at the estimated operating point. See the example {doc}`/drive_examples/current_vector/plot_2kw_im_cvc_adapt`.

## For Synchronous Machines

In synchronous machine drives, the flux linkage and the torque are estimated. In sensorless drives, the rotor speed and position are also estimated {cite}`Jon1989,Cap2001,Pii2008,Hin2018`. This document describes an observer design implemented in the {class}`motulator.drive.control.sm.FluxObserver` and {class}`motulator.drive.control.sm.SpeedFluxObserver` classes, based on {cite}`Hin2018`. The observer supports both sensorless and sensored operating modes and accounts for magnetic saturation.

### Machine Model

The synchronous machine model in rotor coordinates rotating at $\omegam$ is

```{math}
---
label: sm_model_obs
---
    \frac{\D\psis}{\D t} &= \us - \Rs\is - \jj\omegam\psis \\
    \frac{\D\thetam}{\D t} &= \omegam \\
    \is &= \isfcn(\psis) \\
    \tauM &= \frac{3 \np}{2}\IM\left\{\is\psis^*\right\}
```

where $\isfcn$ is the current map (see {ref}`synchronous_machine`). If the magnetic saturation is omitted, the current is $\is = (\psid - \psif)/\Ld + \jj\psiq/\Lq$.

### Coordinate Transformation

The control system operates in estimated rotor coordinates, $\thetac = \hatthetam$, aligned at the rotor angle estimate. In these coordinates, the measured current and the realized voltage (obtained from the PWM algorithm), respectively, are

```{math}
---
label: is_prime
---
    \is' = \iss \e^{-\jj\hatthetam} \qquad
    \us' = \uss \e^{-\jj\hatthetam}
```

Due to the estimation error $\tildethetam = \thetam - \hatthetam$, the current $\is'$ generally differs from the current $\is$ (and similarly for the voltage).

### Flux and Position Observer

Based on {eq}`sm_model_obs`, a nonlinear state observer is formulated as

```{math}
---
label: sm_obs
---
    \frac{\D \hatpsis}{\D t} &= \us' - \hatRs\is' - \jj\omegac\hatpsis + \koa \eo + \kob \eo^* \\
    \frac{\D\hatthetam}{\D t} &= \hatomegam + \kotheta \np\varepsilon = \omegac
```

where $\us'$ is the realized voltage estimate obtained from the PWM algorithm, $\omegac$ is the angular speed of the coordinate system, and $\koa$, $\kob$, and $\kotheta$ are observer gains. Furthermore, $\hatomegam = \np \hatomegaM$ is the estimated rotor speed (in electrical rad/s) and $\varepsilon$ is the rotor position estimation error (in mechanical rad). The flux estimation error is

```{math}
---
label: sm_eo
---
    \eo = \hatpsisfcn(\is') - \hatpsis
```

where $\hatpsisfcn$ is the flux map estimate. The position estimation error signal is

```{math}
---
label: sm_obs_eps
---
    \varepsilon = h \varepsilon_\mathrm{ext} - \frac{1 - h}{\np}\IM\left\{ \frac{\eo}{\hatpsiaux} \right\}
```

where $\varepsilon_\mathrm{ext}$ is an externally supplied error signal and $h \in [0, 1]$ is its weight. The second term is the model-based (back-EMF) error signal obtained from {eq}`sm_obs` and {eq}`sm_eo` {cite}`Hin2018`. Setting $h = 0$ gives sensorless operation, where the error signal is generated internally. In sensored drives, $h = 1$ is used together with

```{math}
---
label: sm_obs_eps_sensored
---
    \varepsilon_\mathrm{ext} = \thetaMmeas - \hatthetam/\np
```

where $\thetaMmeas$ is the measured mechanical angular position. Intermediate values $0 < h < 1$ blend the two error signals. As shown below, the observer gain $\kob$ follows the same weight, so the gain selection is consistent for any $h$.

The mechanical position is used in these signals for compatibility with the generic speed observer {eq}`speed_obs`. The torque estimate is given by

```{math}
---
label: sm_obs_tauM
---
    \hattauM = \frac{3\np}{2}\IM\left\{\is' \hatpsis^* \right\}
```

This observer structure is used in the {class}`motulator.drive.control.sm.FluxObserver` class. The implementation also contains optional PM-flux adaptation {cite}`Tuo2018`, see the {doc}`/drive_examples/current_vector/plot_2kw_ipmsm_cvc_adapt` example.

```{note}
Since the current is measured, the observer is fundamentally corrected by means of the current estimation error. However, due to the saliency and magnetic saturation, the current estimation error is convenient to map (or scale in the case of linear magnetics) to the flux linkage error.
```

```{note}
Real-valued column vectors and the corresponding $2\times 2$ gain matrix were used in {cite}`Hin2018`. The complex form in {eq}`sm_obs` has the same degrees of freedom.
```

#### Gain Analysis and Selection

The analysis resembles that of induction machines, see {ref}`im_obs_analysis`. The following results can be derived from the linearized form of {eq}`sm_model_obs` -- {eq}`sm_obs_tauM`, see details in {cite}`Hin2018`.

##### Sensored Drives

In the sensored case, the rotor position estimation error is decoupled from the flux estimation, i.e., it acts as an external disturbance in the flux estimation. Therefore, the gain $\kob = 0$ can be selected. Using {eq}`sm_model_obs` and {eq}`sm_obs`, the linearized estimation-error dynamics become

```{math}
---
label: sm_tilde_psis_sensored
---
    \frac{\D \Delta\tildepsis}{\D t} = -(\koa + \jj\omegamo)\Delta\tildepsis
```

where $\Delta$ marks the small-signal quantities, the subscript 0 marks the operating-point quantities, and $\tildepsis = \psis - \hatpsis$ is the estimation error. The pole can be arbitrarily placed via the gain $\koa$. Well-damped dynamics are obtained simply with a real gain, $\koa = \sigma$, resulting in the pole at $s = -\sigma - \jj\omegamo$, where $\sigma = 2\pi \cdot 15$ rad/s is used as the default value in sensored drives, if the observer gain `k_o` is not given in the controller configuration.

(sm_obs_sensorless)=

##### Sensorless Drives

To decouple the flux estimation from the rotor angle, the gains of {eq}`sm_obs` have to be of the form {cite}`Hin2018`

```{math}
---
label: k1k2_sensorless
---
    \koa = \sigma \qquad
    \kob = \frac{\sigma\hatpsiaux}{\hatpsiaux^*}
```

where $\hatpsiaux = \hatpsiaux(\is')$ is the estimate of the auxiliary flux \[see {eq}`sm_mtpa_aux` in {ref}`synchronous_machine`\] and $\sigma$ is the attenuation, i.e., the resulting characteristic polynomial is $D(s) = s^2 + 2\sigma s + \omegamo^2$. By default, the attenuation in sensorless drives is scheduled as

```{math}
---
label: sigma_sensorless
---
    \sigma = \frac{\beta}{2} + \zeta_\infty |\hatomegam |
```

where $\zeta_\infty$ is the desired damping ratio at high speeds. At zero speed, one pole is placed at $s = 0$ and another at $s = -\beta$. An unstable double pole at $s = 0$ is avoided, which enables a stable start of the machine. If the observer gain `k_o` is not given in the controller configuration, the default values $\zeta_\infty = 0.2$ and $\beta = (\hatRs/2)(1/\hat{L}_\mathrm{dd} + 1/\hat{L}_\mathrm{qq})$ are used, where the incremental inductances are evaluated at zero current.

```{note}
The choice of $\beta$ is a compromise. It damps the flux estimation error near zero speed, but it increases the sensitivity to parameter errors at low speeds. In the linearized steady state, the rotor-angle estimation error caused by an error in the flux map scales with $\sigma/|\omegamo| = \zeta_\infty + \beta/(2|\omegamo|)$, and the error caused by an error in the stator resistance with $\sigma/\omegamo^2$. At low speeds, an overestimated d-axis flux linkage (e.g., the PM-flux linkage) is more harmful than a moderately underestimated one.
```

Since the gain $\kob$ decouples the flux estimation from the rotor angle only to the extent that the model-based error signal is used, it is scheduled with the same weight $h$ as in {eq}`sm_obs_eps`, i.e., $\kob = (1 - h)\sigma\hatpsiaux/\hatpsiaux^*$. This reduces to {eq}`k1k2_sensorless` for $h = 0$ and to $\kob = 0$ for $h = 1$ (the sensored case above).

### Speed and Flux Observer

To estimate the rotor speed and position, the flux observer {eq}`sm_obs` is extended with the speed observer {eq}`speed_obs` in the {class}`motulator.drive.control.sm.SpeedFluxObserver` class. The error signal is defined above in {eq}`sm_obs_eps`.

#### Gain Analysis and Selection

The flux observer design decouples the speed and position estimation from the flux estimation. Therefore, the speed estimation dynamics can be analyzed separately. Assuming an ideal measurement ($\thetaMmeas = \thetaM$) in the sensored case, the estimation dynamics are identical for both sensored and sensorless drives.

For the observer {eq}`speed_obs`, the linearized estimation dynamics are

```{math}
---
label: sm_speed_obs_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} =
    \frac{(J/\hat{J}) s^3 + (J/\hat{J}) \kotheta s^2 + \koomega s + \kotau/\hat{J}}{s^3 + \kotheta s^2 + \koomega s + \kotau/\hat{J}}
```

where the stiff mechanical model is assumed in the derivation. The critically damped design is obtained by setting $\kotheta = 3\alphao$, $\koomega = 3\alphao^2$, and $\kotau = \alphao^3 \hat{J}$.

As a special case of {eq}`speed_obs`, setting $\hat{J} = \infty$ and $\kotau = 0$ yields {eq}`speed_obs_ro`. This reduced-order estimator gives the second-order estimation dynamics

```{math}
---
label: sm_speed_obs_ro_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} = \frac{\alphao^2}{(s + \alphao)^2}
```

The critically damped design is obtained by setting $\kotheta = 2\alphao$ and $\koomega = \alphao^2$, where $\alphao$ is the desired pole location. The inertia estimate is avoided, but the lag limits achievable speed-control bandwidth {cite}`Tii2025a`.

(sm_obs_margin)=

#### Margin Against an Overestimated q-Axis Inductance

In sensorless drives, the errors of the flux map shift the rotor angle estimate. If the flux map overestimates the q-axis inductance, the angle estimate lags the rotor in proportion to the torque. A torque change then appears in the speed estimate as a speed change in the opposite direction, which the speed controller amplifies. The speed may oscillate at light load, particularly if the auxiliary flux is small and the inertia and the bandwidths of the speed estimation and the speed control are large. An underestimated q-axis inductance does not cause this oscillation, but a large underestimate reduces the damping of the speed control.

A margin is obtained by scaling the q-axis flux linkage of the flux map by the factor $c_\mathrm{q}$ in the model-based error signal of {eq}`sm_obs_eps`, which becomes

```{math}
---
label: sm_obs_eps_margin
---
    \varepsilon = h \varepsilon_\mathrm{ext} - \frac{1 - h}{\np}\IM\left\{ \frac{\eo - \jj (1 - c_\mathrm{q}) \IM\{\hatpsisfcn(\is')\}}{\hatpsiaux} \right\}
```

The factor $c_\mathrm{q} = 1$ gives {eq}`sm_obs_eps`. A factor slightly below one, e.g., $c_\mathrm{q} = 0.95$, reduces the q-axis flux linkage of the model by 5% in the error signal, while the flux estimate, the auxiliary flux, and the PM-flux estimation use the model as such. The resulting margin against an overestimated q-axis inductance depends on the operating point and on the bandwidths, so it should be checked by simulation, see the example {doc}`/drive_examples/flux_vector/plot_6kw_pmsyrm_sat_fvc`. A larger margin increases the angle estimation error under load and, if too large, reduces the damping of the speed control. The factor, $0 < c_\mathrm{q} \leq 1$, is given as `c_q` in the configuration of the current-vector or flux-vector controller.

### Signal Injection

At low speeds, the back-EMF-based error signal in {eq}`sm_obs_eps` becomes unreliable. In salient machines, the error signal can be obtained by high-frequency signal injection instead. The {class}`motulator.drive.control.sm.SignalInjectionController` class injects a square-wave voltage of the amplitude $U_\mathrm{inj}$ in the direction of the estimated d-axis, alternating its sign every $N_\mathrm{inj}$ sampling periods {cite}`Kim2012`. Due to the magnetic saliency, a position error causes a q-component in the resulting current ripple in the estimated rotor coordinates. To compensate for the cross-saturation errors, the measured current is mapped to the flux linkage $\hatpsisfcn(\is')$ by the flux map, and the error signal $\varepsilon$ is demodulated from the second difference of its q-component over two injection half-periods {cite}`You2018`. The error signal drives the position estimate as in {eq}`sm_obs` and the speed observer {eq}`speed_obs`, which uses the mechanical model if the inertia estimate is given {cite}`Kim2003` and reduces to {eq}`speed_obs_ro` otherwise. The gains are selected for the critically damped dynamics as above. See the examples {doc}`/drive_examples/signal_inj/plot_2kw_ipmsm_signal_inj` and {doc}`/drive_examples/signal_inj/plot_7kw_syrm_signal_inj`.

## Discrete-Time Implementation

The flux observers {eq}`im_obs` and {eq}`sm_obs` are implemented in discrete time. The equations below are given for a constant sampling period $\Ts$. At each sampling instant $k$, the flux estimate is first corrected,

```{math}
---
label: obs_discrete_corr
---
    \hatpsis^+(k) = \hatpsis(k) + \Ts\left[\koa\eo(k) + \kob\eo^*(k)\right]
```

and then predicted to the next sampling instant using the hold-equivalent model, cf. {cite}`Bot1993,Hin2018`. Over the sampling period, the coordinates rotate at the constant angular speed $\omegac$, the realized stator voltage is constant in stator coordinates, and the resistive voltage drop is constant in the observer coordinates, which gives

```{math}
---
label: obs_discrete
---
    \hatpsis(k+1) = \Phi\left[\hatpsis^+(k) + \Ts\us(k)\right] - \Gamma\hatRs\is(k)
```

where $\us(k)$ is the realized voltage averaged over the sampling period from $k$ to $k + 1$ and

```{math}
---
label: obs_discrete_coeff
---
    \Phi = \e^{-\jj\omegac\Ts} \qquad
    \Gamma = \frac{1 - \Phi}{\jj\omegac}
```

The limit $\Gamma = \Ts$ applies at $\omegac = 0$. All vectors are in the observer coordinates at the instant $k$ (in synchronous machines, $\is'$ and $\us'$ are used). The exact rotation avoids the discretization error in the coordinate transformation, which is particularly useful at high stator frequencies relative to the sampling frequency. In synchronous machines, the estimation error {eq}`sm_eo` is algebraic and needs no discretization.

In induction machines, the current derivative in {eq}`im_eo` is avoided by predicting the rotor flux also with the current model $\D\psiR/\D t = \RR\is - [\alpha + \jj(\omegac - \omegam)]\psiR$, which follows from {eq}`im_model_obs`. Its hold-equivalent model, with the exact rotation at $\omegac - \hatomegam$, gives

```{math}
---
label: im_obs_discrete_cm
---
    \hat{\boldsymbol{\uppsi}}_\mathrm{R,cm}(k+1) = \Phi_\mathrm{r}\hatpsiR^+(k) + \Gamma_\mathrm{r}\left[\hatRR\is(k) - \hatalpha\hatpsiR^+(k)\right]
```

where $\hatpsiR^+(k) = \hatpsis^+(k) - \hatLsgm\is(k)$, and $\Phi_\mathrm{r}$ and $\Gamma_\mathrm{r}$ are given by {eq}`obs_discrete_coeff` with $\omegac$ replaced by $\omegac - \hatomegam$. The estimation error is the difference between the rotor flux predictions of the current model and the voltage model,

```{math}
---
label: im_obs_discrete_eo
---
    \eo(k) = \frac{\hat{\boldsymbol{\uppsi}}_\mathrm{R,cm}(k) - \hatpsiR(k)}{\Ts}
```

which approaches {eq}`im_eo` as $\Ts \rightarrow 0$. For $\koa = 1$ and $\kob = 0$, the corrected rotor flux equals the current-model prediction. The corrected estimates are the feedback signals for the control system, while the gain {eq}`im_k2_weighted` and the error signals use the prediction $\hatpsiR(k)$. If the sampling period varies, the estimation error is accumulated over the previous sampling period, whose length is then used in the correction {eq}`obs_discrete_corr`. A similar structure, in which the voltage is assumed to be constant in synchronous coordinates, is used in {cite}`Bot1993`.
