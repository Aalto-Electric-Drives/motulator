# Self-Commissioning

Self-commissioning identifies the machine model with the drive itself before the drive is put into operation. The methods described here run at standstill, with a free shaft and without a motion sensor. A test control system, see {class}`motulator.drive.commissioning.StandstillTestControlSystem`, excites the machine and logs the voltages and the currents, and the parameters are fitted to the logged data afterwards by the functions of the {mod}`motulator.drive.commissioning` package. The stator voltages are computed from the duty ratios and the measured DC-bus voltage, so they need not be measured directly.

(converter_identification)=

## Voltage Error of the Converter

The dead time and the threshold voltage of the power semiconductor devices cause a voltage error that depends on the directions of the phase currents. Since the stator voltage is computed from the duty ratios, this error should be compensated for in sensorless control, see {class}`motulator.common.control.InverterNonlinearity`. The voltage error is identified first, so that it can be compensated for in the other tests and in the control. The identification follows {cite}`Bed2015`. During the dead time, the phase current charges the output capacitance of the converter leg, which reduces the voltage error at low currents. Using phase a as an example, the voltage of a phase is reduced by

```{math}
---
label: converter_voltage_error
---
    u_\mathrm{err}(\iA) =
    \begin{cases}
        \dfrac{u_\delta}{2}\dfrac{\iA}{i_\mathrm{th}}, & |\iA| < i_\mathrm{th} \\[2ex]
        u_\delta\left(1 - \dfrac{i_\mathrm{th}}{2|\iA|}\right)\mathrm{sign}(\iA), & |\iA| \geq i_\mathrm{th}
    \end{cases}
```

where $\iA$ is the phase current, $u_\delta$ is the voltage error approached at high currents, and $i_\mathrm{th}$ is the threshold current, which charges the capacitance just within the dead time. This model is the default of the current-direction function {class}`motulator.common.utils.SmoothSign`, to which another function of the phase current divided by the threshold current can be given instead.

The tests are DC current steps along one axis, run by the {class}`motulator.drive.commissioning.SingleAxisTestController` class. Without the compensation, the DC voltage is

```{math}
---
label: converter_dc_voltage
---
    \mathbf{U}_0 = \Rs\mathbf{I}_0 + \frac{2}{3}\left[u_\mathrm{err}(I_\mathrm{a}) + u_\mathrm{err}(I_\mathrm{b})\e^{\jj 2\pi/3} + u_\mathrm{err}(I_\mathrm{c})\e^{\jj 4\pi/3}\right]
```

where $\mathbf{U}_0$ and $\mathbf{I}_0$ are the space vectors of the DC voltage and the DC current in stationary coordinates, and $I_\mathrm{a}$, $I_\mathrm{b}$, and $I_\mathrm{c}$ are the DC phase currents. If the axis is perpendicular to the axis of a phase, e.g., the β axis, this phase carries no current, and the other two phases carry the same current in opposite directions. Their voltage errors then cancel in the neutral-point voltage, and each test gives the voltage error of a phase at one phase current {cite}`Bia2021`. Along other axes, the phases carry different currents, and their voltage errors are separated by means of the model {eq}`converter_voltage_error`. The rotor of an induction machine stays at standstill along any axis. In a synchronous machine with a free rotor, the tests are run along the d axis, see {ref}`sm_converter_voltage_error`.

The DC current is increased in steps, each long enough for the voltage to settle, which takes several rotor time constants in an induction machine. The DC values are the means over the second half of each step. Steps in both directions mitigate the effect of an offset of the current measurement, which changes the results of both directions equally. The DC values are computed by {func}`motulator.drive.commissioning.get_dc_step_data`. For a given $i_\mathrm{th}$, the DC voltage {eq}`converter_dc_voltage` is linear in $\Rs$ and $u_\delta$, which are solved by means of nonnegative least squares. The threshold current giving the smallest residual is selected, similarly to {cite}`Bia2021`, see {func}`motulator.drive.commissioning.fit_converter_voltage_error`. Currents below the threshold current only give the sum of the resistance and of the slope of the voltage error. Therefore, the DC currents should span from below the threshold current to high currents, at which the voltage error approaches $u_\delta$. Since the voltage error approaches $u_\delta$ slowly, fitting a constant voltage error instead would give too high a resistance. The fitted resistance includes the on-state resistance of the power semiconductor devices.

The identified voltage error $u_\delta$ includes the effects of the dead time, the switching delays, and the threshold voltage, which need not be known separately. The dead time $t_\mathrm{d}$ causes the voltage error $\udc t_\mathrm{d}/\Tsw$ at high currents, where $\udc$ is the DC-bus voltage and $\Tsw$ is the carrier period. Therefore, the tests are run at the switching frequency and the DC-bus voltage of the normal operation. The identified model {class}`motulator.drive.commissioning.ConverterVoltageError` is a duty-ratio error, which is given to {class}`motulator.common.control.PWM` for the compensation. The compensation is too large in a leg that is clamped to a DC rail, as in discontinuous PWM and in overmodulation, since the dead time causes no voltage error in such a leg.

See the examples {doc}`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`, {doc}`/drive_examples/commissioning/plot_2kw_syrm_standstill`, and {doc}`/drive_examples/commissioning/plot_6kw_pmsyrm_standstill`.

## For Induction Machines

The identification of induction machines follows {cite}`Mol2021`. It gives the parameters of the Γ model with the main-flux saturation and the cage impedance, see {doc}`/model/drive/induction_machine`. The stator is fed along one axis, and the current of the perpendicular axis is controlled to zero. The stator current and the stator flux linkage are then parallel, so no torque is produced, and the rotor stays at standstill. In the following, $u$, $i$, and $\psi$ are the components of the stator voltage, the stator current, and the stator flux linkage along the axis of the tests.

The tests are run by the {class}`motulator.drive.commissioning.SingleAxisTestController` class. The current is controlled by a PI controller, whose gains $\kp = 2\alphac\hat{L}$ and $\ki = \alphac^2\hat{L}$ depend on a rough estimate $\hat{L}$ of the leakage inductance and on the bandwidth $\alphac$. The bandwidth should be low to ensure stability. See the examples {doc}`/drive_examples/commissioning/plot_2kw_im_standstill` and {doc}`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`.

### Stator Inductance and Resistance

The saturable stator inductance is identified by means of flux-integration tests, which are based on the robust flux-integration test {cite}`Ert2019`. [Figure 1](fig:im_flux_integration) shows a test. The current reference steps from zero to a DC current at $t = 0$ and is kept constant until $t = 2\tau$. The integration time $\tau$ has to be long enough for the flux linkage to settle, which takes about five rotor time constants. In the second half of the step, the voltage only covers the voltage drop caused by the stator resistance and the converter. The flux linkage at the DC current $I_0$ is then

```{math}
---
label: im_flux_integration
---
    \hat{\psi}_0 = \sum_{k \in \mathcal{K}} \Ts \left(u_k - \frac{U_0}{I_0}\bar{\imath}_k\right)
```

where $u_k$ is the voltage of the sampling period $k$ and $\bar{\imath}_k = (i_k + i_{k+1})/2$ is the mean of the currents at its ends. The set $\mathcal{K}$ contains the sampling periods of the first half, and $U_0$ and $I_0$ are the means of the voltage and the current over the second half. The voltage drop is thus assumed to be proportional to the current, and the estimate is the shaded area in the figure. If the current reached $I_0$ immediately, {eq}`im_flux_integration` would equal the integral of the voltage over the first half minus that over the second half, as in the original test. Since the voltage drop is subtracted at each sample, the rise time of the current causes no error through the resistive voltage drop. Since {eq}`im_flux_integration` gives the change of the flux linkage, the flux linkage has to be zero at the start of a test. Therefore, a test is preceded by a zero-current step that is long enough for the flux linkage to decay, unless the flux linkage is zero at the beginning of the tests.

```{figure} ../figs/im_flux_integration.svg
---
name: fig:im_flux_integration
class: invert-colors-dark
width: 100%
align: center
alt: Flux-integration test
---
*Figure 1:* Flux-integration test. The current is controlled to the DC value $I_0$, and the voltage settles to the DC value $U_0$. The shaded area between the voltage and the scaled current over the first half of the step is the flux linkage estimate $\hat{\psi}_0$.
```

The tests are repeated for several DC currents in both directions. An offset of the current measurement shifts the results of both directions equally, and its effect is mitigated by the average

```{math}
---
label: im_flux_average
---
    \hat{\psi}_0 = \frac{\hat{\psi}_0^+ - \hat{\psi}_0^-}{2}
```

where the superscripts refer to the positive and the negative test. The DC currents and the DC voltages are averaged in the same way, see {func}`motulator.drive.commissioning.get_flux_integration_data`. The saturable stator inductance

```{math}
---
label: im_stator_inductance
---
    \Ls(\abspsis) = \frac{L_\mathrm{su}}{1 + (\abspsis/c)^S}
```

where $L_\mathrm{su}$ is the unsaturated inductance and $c$ and $S$ are positive constants, see {class}`motulator.drive.utils.StatorInductance`, is fitted to the averaged results such that $I_0 \approx \hat{\psi}_0/\Ls(\hat{\psi}_0)$. For a given exponent $S$, this current is linear in the coefficients $1/L_\mathrm{su}$ and $1/(L_\mathrm{su}c^S)$, which are solved by means of nonnegative least squares. The exponent giving the smallest residual is selected, as in the fit of the saturation model of synchronous machines {cite}`Hin2017`. The fit is implemented in {func}`motulator.drive.commissioning.fit_stator_inductance`.

The tests can also be run without identifying the voltage error of the converter, see {ref}`converter_identification`. The stator resistance is then the slope of the DC voltage $U_0$ as a function of the DC current $I_0$, which is fitted by least squares together with a constant voltage error of the converter, see {func}`motulator.drive.commissioning.fit_stator_resistance`. This resistance includes the incremental resistance of the converter, which the control system also sees if the voltage error of the converter is not compensated for. Since the incremental resistance of the converter varies at low currents, the DC currents should be in the linear region of the converter voltage error.

The example {doc}`/drive_examples/commissioning/plot_2kw_im_standstill`, whose converter is ideal, uses this resistance. In the example {doc}`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`, the voltage error of the converter is identified and compensated for in the other tests and in the control. For the effect of the compensation in sensorless control, see the example {doc}`/drive_examples/current_vector/plot_2kw_im_dead_time_cvc`.

### Cage Impedance and Leakage Inductance

After the flux-integration tests, a sinusoidal voltage of the angular frequency $\omega$ is superimposed on the DC voltage of a current step. The DC bias keeps the current in the linear region of the converter voltage error, and the amplitude should be small for the small-signal model to hold. The frequencies should be higher than the inverse rotor time constant, since lower frequencies mainly excite the main flux. During these steps, the current controller is held at the DC voltage of the preceding current step, and the sinusoid is added to this voltage. The stator impedance $Z_\mathrm{s}(\jj\omega)$ is the ratio of the voltage and current phasors, which are computed with the discrete Fourier transform over an integer number of periods, see {func}`motulator.drive.commissioning.get_impedance_data`.

The stator impedance consists of the stator resistance in series with the incremental stator inductance

```{math}
---
label: im_incremental_inductance
---
    L_\mathrm{t} = \frac{L_\mathrm{su}}{1 + (1 + S)(\abspsis/c)^S}
```

at the DC-bias flux linkage $\abspsis$, which is in parallel with the rotor branch. Hence, the impedance of the rotor branch, see {func}`motulator.drive.commissioning.rotor_branch_impedance`, is

```{math}
---
label: im_rotor_branch
---
    Z_\mathrm{r}(\jj\omega) = \frac{\jj\omega L_\mathrm{t}\left[Z_\mathrm{s}(\jj\omega) - \Rs\right]}{\jj\omega L_\mathrm{t} + \Rs - Z_\mathrm{s}(\jj\omega)}
```

The rotor branch consists of the leakage inductance in series with the cage impedance, $Z_\mathrm{r}(\jj\omega) = \jj\omega L_\ell + Z_\mathrm{c}(\jj\omega)$, see {ref}`im_cage_impedance`. Since the leakage inductance does not affect the real part, the parameters $R_0$, $L_0$, and $R_1$ of the first-order ladder are fitted to $\RE\{Z_\mathrm{r}(\jj\omega)\}$ by means of nonlinear least squares, which requires at least three frequencies, see {func}`motulator.drive.commissioning.fit_rotor_impedance`. Without the deep-bar effect, the cage impedance is the rotor resistance $R_0$, the mean of the real parts. Finally, the leakage inductance is the mean of $\IM\{Z_\mathrm{r}(\jj\omega) - Z_\mathrm{c}(\jj\omega)\}/\omega$ over the frequencies.

If the rotor slots are closed, the leakage inductance saturates as a function of the rotor current, mainly due to the saturation of the rotor slot bridges. Due to the cross-saturation, it also depends on the main flux. The small-amplitude steps give the incremental leakage inductance at the DC bias, which can be considerably higher than the leakage inductance under load. Therefore, the steps are continued at a constant frequency with increasing amplitudes. The leakage inductance of each step is $\IM\{Z_\mathrm{r}(\jj\omega) - Z_\mathrm{c}(\jj\omega)\}/\omega$ with the fitted cage impedance {cite}`Mol2020`, see {func}`motulator.drive.commissioning.get_leakage_data`. It is the equivalent inductance of the fundamental component at the amplitude of the rotor current, which is the amplitude of the stator current multiplied by $|Z_\mathrm{s}(\jj\omega) - \Rs|/|Z_\mathrm{r}(\jj\omega)|$. The control system uses the leakage inductance of the step whose rotor current amplitude is closest to the nominal current.

## For Synchronous Machines

The identification of the magnetic model of a synchronous reluctance machine (SyRM) follows {cite}`Hin2017`. The machine is excited by bipolar voltage pulses, with a free rotor. The tests are run in the coordinates of the d axis, so its direction has to be known. In a machine with permanent magnets (PMs), also the direction of the PMs and the PM-flux linkage are needed. These quantities are identified as described below, in the order of the tests. See the examples {doc}`/drive_examples/commissioning/plot_2kw_syrm_standstill` and {doc}`/drive_examples/commissioning/plot_6kw_pmsyrm_standstill`.

### Direction of the d Axis

The direction of the d axis is estimated from the saliency with pulse tests (described below) along the α and β axes of stationary coordinates. The resistive voltage drop is negligible in these tests. The current limits should be low, e.g., a few percent of the base current for a rotor of low inertia, since the reluctance torque could turn the rotor and leave it rotating in the following tests. At low currents, the magnetic model is linear,

```{math}
---
label: sm_saliency
---
    \begin{bmatrix} i_\upalpha \\ i_\upbeta \end{bmatrix} =
    \begin{bmatrix}
        \varGamma_{\upalpha\upalpha} & \varGamma_{\upalpha\upbeta} \\
        \varGamma_{\upbeta\upalpha} & \varGamma_{\upbeta\upbeta}
    \end{bmatrix}
    \begin{bmatrix} \psi_\upalpha \\ \psi_\upbeta \end{bmatrix}
```

where the components of the flux linkage are relative to its value at zero current. The elements of the inverse inductance matrix are fitted to the samples by means of linear least squares, see {func}`motulator.drive.commissioning.estimate_d_axis`. The direction of the minimum inductance is at the angle $\vartheta$ given by

```{math}
---
label: sm_saliency_angle
---
    2\vartheta = \arg\left\{\varGamma_{\upalpha\upalpha} - \varGamma_{\upbeta\upbeta} + \jj(\varGamma_{\upalpha\upbeta} + \varGamma_{\upbeta\upalpha})\right\}
```

This estimation of the rotor angle from the inductance matrix in stationary coordinates follows {cite}`Oga1998`, where the matrix is estimated from the current harmonics caused by the PWM. The saliency gives the direction modulo π. In a SyRM, the d axis is the direction of the maximum inductance, i.e., at $\vartheta + \pi/2$. In a machine with PMs along the d axis, the d axis is typically the direction of the minimum inductance, i.e., at $\vartheta$.

### Direction of the PMs

The direction of the PMs is typically detected from the magnetic saturation caused by them, e.g., {cite}`Kim2004`. Here, it is detected from the rotation of the free rotor instead, which does not depend on the saturation characteristics. A positive and an equally long negative current step are fed along the axis at $\hat{\vartheta}_1 + \pi/2$, where $\hat{\vartheta}_1$ is the estimated direction of the d axis. Since the current is perpendicular to the estimated d axis, the reluctance torque is zero at the start. If the estimated d axis points to the PMs, the PM torque accelerates the rotor in the positive direction during the positive step, and the negative step brings it approximately to rest. Otherwise, the rotor turns in the negative direction. The direction of the d axis is then estimated again, which gives $\hat{\vartheta}_2$. The sign of the rotation $\hat{\vartheta}_2 - \hat{\vartheta}_1$, wrapped into the range $[-\pi/2, \pi/2)$, resolves the direction of the PMs, see {func}`motulator.drive.commissioning.resolve_pm_polarity`. The rotation should be small compared with π/2, e.g., a few degrees, but larger than the errors of the estimates.

(sm_converter_voltage_error)=

### Stator Resistance and Voltage Error of the Converter

The stator resistance and the voltage error of the converter are identified from the DC voltages of current steps, see {ref}`converter_identification`. The steps are fed along the estimated d axis, where the current produces no torque. In a SyRM, the d axis is a stable equilibrium of the free rotor at any current. In a machine with PMs whose d axis is the direction of the minimum inductance, the reluctance torque turns the rotor away from the d axis at high currents. The currents of the steps then have to be low enough for the PM torque to exceed the reluctance torque. The voltage error is compensated for in the pulse tests and in the control.

### Pulse Tests

The pulse tests are run by the {class}`motulator.drive.commissioning.PulseTestController` class in the coordinates of the estimated d axis. The voltage of an excited axis is reversed whenever its current exceeds the current limit, which gives bipolar voltage pulses. The tests along the d and q axes give the self-axis saturation characteristics, and the test along both axes gives the cross-saturation characteristics. The flux linkage is integrated from the beginning of each test as

```{math}
---
label: sm_pulse_flux
---
    \psis(k+1) = \psis(k) + \Ts\left[\us(k) - \hat{R}_\mathrm{s}\bar{\mathbf{i}}_\mathrm{s}(k)\right]
```

where $\bar{\mathbf{i}}_\mathrm{s}(k)$ is the mean of the currents at the ends of the sampling period $k$ and $\hat{R}_\mathrm{s}$ is the stator resistance estimate. Each test starts at zero current, where the flux linkage equals the PM-flux linkage $\psif$, which is zero in a SyRM. The voltage error of the converter is compensated for in the tests. The flux linkage samples are computed by {func}`motulator.drive.commissioning.get_pulse_test_data`.

Since the reluctance torque turns the d axis of a free rotor toward the current, an error of the estimated d axis grows during the q-axis test. Therefore, the current limit of the q axis should be low enough to avoid the rotor movement. If the inertia is known, the rotor angle can be solved from the equation of motion, the torque being computed from the current and the flux linkage, and the samples are transformed to rotor coordinates. The rotor angle at the end of the recorded time series can then initialize the rotor angle estimate of the observer in sensorless control. If the inertia is unknown, the rotor movement can be reduced by sequencing the voltage pulses such that the integral and the double integral of the torque vanish, so that the rotor returns to rest at its initial angle after each test {cite}`Lee2023`.

In a machine with PMs, the q-axis current also produces the PM torque. The resulting movement can be reduced by beginning the q-axis test with a negative pulse, which is reversed when the current reaches a fraction of the current limit. Correspondingly, after the last current peak, which is positive, the current is driven to the same negative fraction before it is driven to zero. This final pulse is applied if the q axis is the last one to complete its cycles. If the torque is proportional to the q-axis current, the resistive voltage drop is negligible, and the magnetic energy of the q axis at the fraction of the current limit is half of that at the limit, the speed of the rotor is zero at the current peaks and after the test. Without saturation, the fraction is $1/\sqrt{2}$. In general, the movement is not canceled exactly, e.g., due to the resistive voltage drop and the reluctance torque in the cross-saturation test.

For given exponents, the algebraic saturation model {cite}`Qu2012b`, see {class}`motulator.drive.utils.SaturationModelSyRM`, is linear in its coefficients. The coefficients are fitted to the samples by means of nonnegative least squares for each candidate set of exponents, and the set giving the smallest residual is selected, see {func}`motulator.drive.commissioning.fit_saturation_model`. In a machine with PMs, the saturation model {cite}`Lel2024`, see {class}`motulator.drive.utils.SaturationModelPMSyRM`, also includes the saturation of the rotor bridges. Since this model is nonlinear in some of its parameters, all its parameters, including the exponents, are fitted by means of nonlinear least squares, see {func}`motulator.drive.commissioning.fit_pmsyrm_saturation_model`. In this fit, the current errors are weighted by $1/(|\is| + 0.1i_\mathrm{max})$, where $i_\mathrm{max}$ is the largest current magnitude of the samples. The weighting emphasizes the samples at low currents, since sensorless control at light load is sensitive to the errors of the model at low currents. Alternatively, a GradNet flux map {cite}`Li2026` can be trained from the samples, see {ref}`sm_magnetic_saturation`.

### PM-Flux Linkage

The PM-flux linkage induces no voltage at standstill. Hence, the pulse tests give the flux map only up to the PM-flux linkage, whose rough estimate is used as the initial value in {eq}`sm_pulse_flux`. At start-up, the PM-flux adaptation {cite}`Tuo2018` of the observer, see {class}`motulator.drive.control.sm.FluxObserver`, estimates the PM-flux linkage while the drive runs at a sufficient speed. The magnetic model is then fitted again to the samples computed with this estimate.
