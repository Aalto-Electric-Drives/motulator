# Observers

Observers estimate the internal state of electrical machines. We first present a rotor speed observer used in both induction and synchronous machine drives. Then, we describe the flux observers for induction and synchronous machines, which cover sensored and sensorless drives and account for magnetic saturation. The vector controllers take the observer as an argument. You can also use your own observer, see {class}`motulator.drive.control.sm.Observer` and the example {doc}`/drive_examples/extending/plot_2kw_ipmsm_custom_observer`.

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

where $\hatomegaM$ is the speed estimate, $\hattauM$ is the electromagnetic torque estimate, $\hattauL$ is the load torque estimate, and $\koomega$ and $\kotau$ are the observer gains. The error signal $\varepsilon$ is based on the speed estimation error in induction machines and on the position estimation error in synchronous machines, see below.

As a special case, setting $\hat{J} = \infty$ and $\kotau = 0$ yields the commonly used reduced-order estimator {cite}`Har2001`

```{math}
---
label: speed_obs_ro
---
    \frac{\D \hatomegaM}{\D t} = \koomega \varepsilon
```

which corresponds to a low-pass filter of the true speed. The full-order observer {eq}`speed_obs` uses the mechanical model to avoid the lag inherent in such filtering. The inertia estimate $\hat{J}$ can be safely overestimated.

The observer structure {eq}`speed_obs` was originally proposed for sensored servo drives {cite}`Lor1991` and for signal-injection methods {cite}`Kim2003`. We use it also in model-based sensorless control, where the error signal comes from the flux observer instead of a measured speed or position. In sensorless drives, the gains of the flux observers below decouple the speed estimation from the flux estimation. Therefore, the speed estimation dynamics can be analyzed separately, and they are the same as in sensored drives with an ideal measurement.

## For Induction Machines

In induction machine drives, the flux linkages and torque are estimated. In sensorless drives, the rotor speed is also estimated. Sensored and sensorless reduced-order observer designs {cite}`Ver1988,Har2001,Hin2010` are available in the {class}`motulator.drive.control.im.FluxObserver` and {class}`motulator.drive.control.im.SpeedFluxObserver` classes.

### Machine Model

The observer uses the Γ model, see {ref}`im_control_model` in {doc}`/model/drive/induction_machine`. In a coordinate system rotating at the angular speed $\omegac$, the voltage equations are

```{math}
---
label: im_model_obs
---
    \frac{\D \psis}{\D t} &= \us - \Rs\is - \jj\omegac\psis \\
    \frac{\D \psir}{\D t} &= -\mathbf{u}_\mathrm{c} - \jj(\omegac - \omegam)\psir
```

where $\mathbf{u}_\mathrm{c}$ is the voltage across the cage impedance, $\mathbf{u}_\mathrm{c} = \Rr\ir$ without the deep-bar effect. The stator flux linkage $\psis$ is given by {eq}`im_control_flux` and the rotor current $\ir$ by {eq}`im_currents`, as functions of the stator current $\is$ and the rotor flux linkage $\psir$. For the inverse-Γ model {eq}`im_inv_gamma_fluxes` with constant parameters, the rotor voltage equation becomes

```{math}
---
label: im_model_obs_inv_gamma
---
    \frac{\D \psiR}{\D t} = \RR\is - \left[\alpha + \jj(\omegac - \omegam)\right]\psiR
```

where $\alpha = \RR/\LM$.

### Flux Observer

A reduced-order observer is implemented in the {class}`motulator.drive.control.im.FluxObserver` class {cite}`Hin2010`. It combines two models of the rotor flux linkage: the voltage model, which follows from the stator voltage equation and the measured stator current, and the current model, which is the rotor voltage equation. For the inverse-Γ model with constant parameters, the observer is

```{math}
---
label: im_obs
---
    \frac{\D \hatpsis}{\D t} = \us - \hatRs\is - \jj\omegac\hatpsis + \koa\eo + \kob\eo^*
```

where the estimates are marked with the hat, $\us$ is the realized voltage estimate obtained from the PWM algorithm, $\koa$ and $\kob$ are complex gains, and $^*$ marks the complex conjugate. The estimation error is

```{math}
---
label: im_eo
---
    \eo = \hatLsgm\frac{\D \is}{\D t} - \us + \left(\hatRsgm + \jj\omegac\hatLsgm\right)\is - \left(\hatalpha - \jj\hatomegam\right)\hatpsiR
```

where $\hatpsiR = \hatpsis - \hatLsgm\is$ is the rotor flux estimate and $\hatRsgm = \hatRs + \hatRR$. The error $\eo$ is the rate of change of the rotor flux linkage according to the current model {eq}`im_model_obs_inv_gamma` minus that according to the voltage model. Hence, $\koa = 1$ and $\kob = 0$ give the current model, and $\koa = \kob = 0$ give the voltage model. Furthermore, $\hatomegam = \np\hatomegaM$ represents the filtered rotor speed in sensored drives and the estimated rotor speed in sensorless drives. The torque estimate is $\hattauM = (3\np/2)\IM\{\is\hatpsis^*\}$.

The implementation also takes into account the main-flux saturation and the deep-bar effect, see {ref}`im_obs_discrete`. The observer coordinates rotate at the estimated stator angular frequency, $\omegac = \hatomegam + \hatomegar$. The slip angular frequency $\hatomegar$ is computed as described in {ref}`im_flux_torque_dynamics`, also with the deep-bar effect.

(im_obs_analysis)=

#### Gain Analysis and Selection

The gains are designed using the inverse-Γ model. The estimation-error dynamics are obtained by subtracting {eq}`im_obs` from {eq}`im_inv_gamma_ss`. Assuming accurate parameter estimates, their linearized form is {cite}`Hin2010`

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

In sensored drives, the speed estimation error does not depend on the flux estimation. It is omitted in the analysis, $\Delta\tildeomegam = 0$, and $\kob = 0$ is used. The estimation-error dynamics {eq}`tilde_psis` then reduce to {cite}`Ver1988`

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

where $g$ is a unitless positive design parameter, $g = 0.2$ by default. In this and the following gains, the observer uses the inverse rotor time constant $\hatalpha = \hatRR/\hatLM$ of the inverse-Γ parameters at the operating point, see {ref}`im_control_model`. The corresponding pole is located at $s = -\alpha - g |\omegamo| - \jj\omegaro$, where $\omegaro = \omegaso - \omegamo$ is the slip angular frequency.

(im_obs_sensorless)=

##### Sensorless Drives

In sensorless drives, the rotor speed estimate $\hatomegam$ is canceled out from the observer equations by choosing {cite}`Hin2010`

```{math}
---
label: inherently
---
    \kob = \frac{\hatpsiR}{\hatpsiR^*} \koa
```

With this choice, the attenuation $\sigma$ of the linearized estimation-error dynamics {eq}`tilde_psis` is assigned by choosing

```{math}
---
label: k1_sensorless
---
    \koa = \frac{\sigma}{\hat \alpha - \jj\hatomegam}
```

which results in the characteristic polynomial $D(s) = s^2 + 2\sigma s + \omegaso^2$. In the default tuning, the attenuation is scheduled as $\sigma = \hat \alpha/2 + \zeta_\infty|\hatomegam|$, where $\zeta_\infty$ is the damping ratio at high speeds, $\zeta_\infty = 0.2$ by default. At zero stator frequency $\omegaso = 0$, the poles are located at $s = 0$ and $s = -2\sigma$, i.e., at $s = -\alpha$ at standstill, which allows stable magnetizing and starting the machine. [Figure 1](fig:poles) shows the corresponding pole placement example.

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

where $\varepsilon_\mathrm{ext}$ is an externally supplied error signal and $h \in [0, 1]$ is its weight. Setting $h = 0$ gives sensorless operation, where the reduced-order speed observer {eq}`speed_obs_ro` becomes essentially the same as the conventional slip-relation-based estimator with a first-order low-pass filter {cite}`Hin2010`. In sensored drives, $h = 1$ is used together with

```{math}
---
label: im_obs_eps_sensored
---
    \varepsilon_\mathrm{ext} = \omegaMmeas - \hatomegaM
```

where $\omegaMmeas$ is the measured speed, filtered by the speed observer to reduce noise (e.g., quantization noise from an incremental encoder). The gain $\kob$ of {eq}`inherently` is multiplied by $1 - h$, which gives the sensored gain $\kob = 0$ for $h = 1$.

#### Gain Analysis and Selection

For the observer {eq}`speed_obs`, the linearized estimation dynamics are

```{math}
---
label: im_speed_obs_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} = \frac{(J/\hat{J})s^2 + \koomega s + \kotau/\hat{J}}{s^2 + \koomega s + \kotau/\hat{J}}
```

where the stiff mechanical model is assumed in the derivation. The critically damped design is obtained by setting $\koomega = 2\alphao$ and $\kotau = \alphao^2 \hat{J}$, where $\alphao$ is the desired pole location.

For the reduced-order estimator {eq}`speed_obs_ro`, the estimation dynamics are of the first order, and the gain $\koomega = \alphao$ places the pole at $s = -\alphao$.

### Stator Resistance Adaptation

In sensorless drives, the stator resistance estimate can be adapted {cite}`Hin2010`. The adaptation law is

```{math}
---
label: im_obs_rs_adapt
---
    \frac{\D\hatRs}{\D t} = \kappa\hatLM\RE\left\{\frac{\eo}{\hatpsiR}\right\}
```

where $\kappa$ is the adaptation rate and $\hatLM$ is the magnetizing inductance of the inverse-Γ parameters at the operating point. The law uses the component of the estimation error along the rotor flux estimate, while the perpendicular component drives the speed estimation in {eq}`im_obs_eps_weighted`. The adaptation is used in sensorless operation only. The estimate is held while the rotor flux is low, e.g., at the start, since the error signal is then unreliable.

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

where $B = \alpha(2\omegaso\omegaro - c) - bA$ and $C = \alpha bc$. Hence, the adaptation rate is negative if $\omegaso\omegaro > 0$ (the motoring and plugging modes) and positive if $\omegaso\omegaro < 0$ (the regenerating mode). Similarly to {cite}`Hin2010`, its magnitude is selected as

```{math}
---
label: im_obs_rs_rate
---
    |\kappa| = k_\mathrm{R}\left(1 - \frac{|\hatomegas|}{\omega_\mathrm{D}}\right)|\hatomegar|
```

for $|\hatomegas| < \omega_\mathrm{D}$ and $\kappa = 0$ otherwise, where $k_\mathrm{R}$ is a design parameter. The adaptation thus fades out near no load and at higher stator frequencies, where the signal-to-noise ratio is poor {cite}`Hin2010`. Furthermore, $|\kappa|$ is limited to the fraction $r$ of the stability limit given by {eq}`im_obs_rs_stability` at the estimated operating point {cite}`Hin2010`. The defaults of $k_\mathrm{R}$, $\omega_\mathrm{D}$, and $r$ are given in the {class}`motulator.drive.control.im.StatorResistanceAdaptation` class. See the example {doc}`/drive_examples/current_vector/plot_2kw_im_cvc_adapt`.

## For Synchronous Machines

In synchronous machine drives, the flux linkage and the torque are estimated. In sensorless drives, the rotor speed and position are also estimated {cite}`Jon1989,Cap2001,Pii2008,Hin2018`. This section describes an observer design implemented in the {class}`motulator.drive.control.sm.FluxObserver` and {class}`motulator.drive.control.sm.SpeedFluxObserver` classes, based on {cite}`Hin2018`.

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

The control system operates in estimated rotor coordinates, $\thetac = \hatthetam$. In these coordinates, the measured current and the realized voltage (obtained from the PWM algorithm), respectively, are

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

where $\omegac$ is the angular speed of the coordinate system, and $\koa$, $\kob$, and $\kotheta$ are observer gains. Furthermore, $\hatomegam = \np \hatomegaM$ is the estimated rotor speed (in electrical rad/s) and $\varepsilon$ is the rotor position estimation error (in mechanical rad). The flux estimation error is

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

where $\varepsilon_\mathrm{ext}$ is an externally supplied error signal and $h \in [0, 1]$ is its weight. The second term is the model-based (back-EMF) error signal obtained from {eq}`sm_obs` and {eq}`sm_eo` {cite}`Hin2018`. Setting $h = 0$ gives sensorless operation. In sensored drives, $h = 1$ is used together with

```{math}
---
label: sm_obs_eps_sensored
---
    \varepsilon_\mathrm{ext} = \thetaMmeas - \hatthetam/\np
```

where $\thetaMmeas$ is the measured mechanical angular position. Intermediate values $0 < h < 1$ blend the two error signals. The torque estimate is $\hattauM = (3\np/2)\IM\{\is'\hatpsis^*\}$. The {class}`motulator.drive.control.sm.FluxObserver` class optionally also estimates the PM-flux linkage {cite}`Tuo2018`, see the {doc}`/drive_examples/current_vector/plot_2kw_ipmsm_cvc_adapt` example.

#### Gain Analysis and Selection

The following results are derived from the linearized forms of {eq}`sm_model_obs` and {eq}`sm_obs` {cite}`Hin2018`.

##### Sensored Drives

In the sensored case, the rotor position estimation error is decoupled from the flux estimation, so the gain $\kob = 0$ can be selected. Using {eq}`sm_model_obs` and {eq}`sm_obs`, the linearized estimation-error dynamics become

```{math}
---
label: sm_tilde_psis_sensored
---
    \frac{\D \Delta\tildepsis}{\D t} = -(\koa + \jj\omegamo)\Delta\tildepsis
```

where $\Delta$ marks the small-signal quantities, the subscript 0 marks the operating-point quantities, and $\tildepsis = \psis - \hatpsis$ is the estimation error. A real gain $\koa = \sigma$ gives the pole $s = -\sigma - \jj\omegamo$. The default is $\sigma = 2\pi \cdot 15$ rad/s.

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

where $\zeta_\infty$ is the damping ratio at high speeds. At zero speed, the poles are at $s = 0$ and $s = -\beta$, which avoids the unstable double pole at $s = 0$ and enables a stable start. The defaults are $\zeta_\infty = 0.2$ and $\beta = (\hatRs/2)(1/\hat{L}_\mathrm{dd} + 1/\hat{L}_\mathrm{qq})$, with the incremental inductances at zero current. A larger $\beta$ damps the flux estimation error near zero speed but increases the sensitivity of the angle estimate to parameter errors at low speeds, where an overestimated d-axis flux linkage (e.g., the PM-flux linkage) is more harmful than a moderately underestimated one.

With the weight $h$ of {eq}`sm_obs_eps`, the gain is $\kob = (1 - h)\sigma\hatpsiaux/\hatpsiaux^*$, which gives {eq}`k1k2_sensorless` for $h = 0$ and the sensored gain $\kob = 0$ for $h = 1$.

### Speed and Flux Observer

To estimate the rotor speed and position, the flux observer {eq}`sm_obs` is extended with the speed observer {eq}`speed_obs` in the {class}`motulator.drive.control.sm.SpeedFluxObserver` class. The error signal is defined above in {eq}`sm_obs_eps`.

#### Gain Analysis and Selection

For the observer {eq}`speed_obs`, the linearized estimation dynamics are

```{math}
---
label: sm_speed_obs_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} =
    \frac{(J/\hat{J}) s^3 + (J/\hat{J}) \kotheta s^2 + \koomega s + \kotau/\hat{J}}{s^3 + \kotheta s^2 + \koomega s + \kotau/\hat{J}}
```

where the stiff mechanical model is assumed in the derivation. The critically damped design is obtained by setting $\kotheta = 3\alphao$, $\koomega = 3\alphao^2$, and $\kotau = \alphao^3 \hat{J}$.

The reduced-order estimator {eq}`speed_obs_ro` gives the second-order estimation dynamics

```{math}
---
label: sm_speed_obs_ro_lin
---
    \frac{\Delta\hatomegaM(s)}{\Delta\omegaM(s)} = \frac{\alphao^2}{(s + \alphao)^2}
```

The critically damped design is obtained by setting $\kotheta = 2\alphao$ and $\koomega = \alphao^2$, where $\alphao$ is the desired pole location. The inertia estimate is avoided, but the lag limits the achievable speed-control bandwidth {cite}`Tii2025a`.

(sm_obs_margin)=

#### Margin Against an Overestimated q-Axis Inductance

If the flux map overestimates the q-axis inductance, the angle estimate lags the rotor in proportion to the torque, and the speed of a sensorless drive may oscillate at light load. A margin is obtained by replacing $\eo$ with $\eo - \jj(1 - c_\mathrm{q})\IM\{\hatpsisfcn(\is')\}$ in the error signal {eq}`sm_obs_eps`, which scales the q-axis flux linkage of the flux map by the factor $c_\mathrm{q}$ (`c_q` of the observer). A factor slightly below one, e.g., $c_\mathrm{q} = 0.95$, gives a margin. A smaller factor increases the angle estimation error under load and, if too small, reduces the damping of the speed control. The margin depends on the operating point and on the bandwidths, so it should be checked by simulation, see the example {doc}`/drive_examples/flux_vector/plot_6kw_pmsyrm_sat_fvc`.

### Signal Injection

At low speeds, the back-EMF-based error signal in {eq}`sm_obs_eps` becomes unreliable. In salient machines, the error signal can be obtained by high-frequency signal injection instead, which is available in the {class}`motulator.drive.control.sm.SignalInjectionObserver` class. A square-wave voltage of the amplitude $U_\mathrm{inj}$ is injected in the direction of the estimated d-axis, alternating its sign every $N_\mathrm{inj}$ sampling periods {cite}`Yoo2011`. Due to the magnetic saliency, a position error causes a q-component in the resulting current ripple in the estimated rotor coordinates. To compensate for the cross-saturation errors, the measured current is mapped to the flux linkage $\hatpsisfcn(\is')$ by the flux map {cite}`Cap2001`, and the error signal $\varepsilon$ is demodulated from the second difference of its q-component over two injection half-periods {cite}`Kim2012`. The error signal drives the position estimate as in {eq}`sm_obs` and the speed observer {eq}`speed_obs` {cite}`Kim2003`, with the critically damped gains above. See the examples {doc}`/drive_examples/signal_inj/plot_2kw_ipmsm_signal_inj` and {doc}`/drive_examples/signal_inj/plot_7kw_syrm_signal_inj`.

(im_obs_discrete)=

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

The limit $\Gamma = \Ts$ applies at $\omegac = 0$. Each vector $\mathbf{x}(k)$ is in the observer coordinates at the instant $k$ (in synchronous machines, $\is'$ and $\us'$ are used). The exact rotation avoids the discretization error in the coordinate transformation, which is particularly useful at high stator frequencies relative to the sampling frequency. In synchronous machines, the estimation error {eq}`sm_eo` is algebraic and needs no discretization.

In induction machines, the current derivative in {eq}`im_eo` is avoided by predicting the rotor flux also with the current model {eq}`im_model_obs_inv_gamma`. Its hold-equivalent model, with the exact rotation at $\omegac - \hatomegam$, gives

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

which approaches {eq}`im_eo` as $\Ts \rightarrow 0$.

The implementation uses the Γ model {eq}`im_model_obs`, which also covers the main-flux saturation and the deep-bar effect. It applies the correction {eq}`obs_discrete_corr` to the rotor flux estimate $\hatpsir$ of the Γ model, with the estimation error {eq}`im_obs_discrete_eo` of the Γ model, and then obtains the stator flux estimate from {eq}`im_control_flux`. With constant parameters and without the deep-bar effect, this equals the inverse-Γ form above, since the rotor flux linkages of the Γ model, and hence the estimation error in the feedback signals, are those of the inverse-Γ model divided by $\gamma$.

The speed observer {eq}`speed_obs` is updated by the forward Euler method, with $\alphao$ replaced by $(1 - \e^{-\alphao\Ts})/\Ts$ in the gain formulas above, which places the poles of the ideal sensored estimation-error dynamics at $z = \e^{-\alphao\Ts}$.
