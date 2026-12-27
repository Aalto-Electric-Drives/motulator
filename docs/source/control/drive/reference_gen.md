# Reference Generation

## For Induction Machines

For induction machines, the {class}`motulator.drive.control.im.FluxReferenceGenerator` class implements a simple reference generation that is used with flux-vector control and observer-based V/Hz control. [Figure 1](fig:im_ref_gen) illustrates this method that consists of field weakening, current limitation (CL), and breakdown torque limitation. With current-vector control, the {class}`motulator.drive.control.im.CurrentReferenceGenerator` class is used instead.

For current limitation, the priority is given to the flux. The stator flux limit and the torque limit, respectively, are

```{math}
---
label: im_cl
---
    \psi_\mathrm{s}^\mathrm{cl} &= \hatLsgm \ismax + \hatabspsiR \\
    \tau_\mathrm{M}^\mathrm{cl} &= \frac{3\np}{2} \frac{\hatabspsiR}{\hatLsgm} \sqrt{(\abspsisref)^2 - (\psi_\mathrm{sd}^\mathrm{cl})^2}
```

where $\hatabspsiR = |\hatpsis - \hatLsgm\is|$ is the rotor flux magnitude estimate of the inverse-Γ model and $\ismax$ is the maximum current. The inverse-Γ parameters are evaluated at the operating point, see {ref}`im_control_model`. The torque limit is the torque at which the current magnitude reaches $\ismax$ for the stator flux reference $\abspsisref$, whose d-component in rotor flux coordinates is then

```{math}
---
label: im_cl_d
---
    \psi_\mathrm{sd}^\mathrm{cl} = \frac{(\abspsisref)^2 + \hatabspsiR^2 - (\hatLsgm \ismax)^2}{2\hatabspsiR}
```

The breakdown torque limit is

```{math}
---
label: im_bd_lim
---
    \tau_\mathrm{M}^\mathrm{b} = k_\mathrm{b}\frac{3\np}{2} \frac{(\abspsisref)^2}{2\hat{L}_\ell}
```

where $k_\mathrm{b}$ is the breakdown torque margin and the leakage inductance estimate can be expressed by means of the inverse-Γ parameters as $\hat L_\ell = [(\hatLM + \hatLsgm)/\hatLM]\hatLsgm$.

See also the {doc}`/drive_examples/flux_vector/plot_2kw_im_sat_fvc` example.

```{figure} ../figs/im_ref_gen.svg
---
name: fig:im_ref_gen
class: invert-colors-dark
width: 100%
align: center
alt: Reference generation for induction machines
---
*Figure 1:* Reference generation for induction machines, including field weakening, current limitation (CL), and breakdown torque limitation. The limited torque reference is denoted by $\overline{\tau}_\mathrm{M}^\mathrm{ref}$ and the nominal stator flux linkage by $\psi_\mathrm{s}^\mathrm{nom}$. The parameter $k_\mathrm{u}$ is the voltage utilization factor.
```

## For Synchronous Machines

For synchronous machines, the {class}`motulator.drive.control.sm.ReferenceGenerator` class implements the optimal reference generation that can be used both with current-vector control and flux-vector control. [Figure 2](fig:sm_ref_gen) illustrates this method, including field weakening, maximum-torque-per-ampere (MTPA), maximum-torque-per-volt (MTPV), and current limitation (CL) {cite}`Mey2006, Awa2018`. [Figure 3](fig:flux_vs_torque) shows an example of the optimal reference characteristics for a 5.6-kW permanent-magnet synchronous reluctance machine (PM-SyRM). See also the {ref}`mtpa_mtpv` document and the {doc}`/drive_examples/flux_vector/plot_6kw_pmsyrm_sat_fvc` example for more details.

In current-vector control, the current reference is driven toward the flux and torque references by a tracking law with the bandwidth $\alpha_\mathrm{ref}$ {cite}`Sar2026`.

Instead of the precomputed lookup tables, the optimal references can be generated online {cite}`Sar2026`. The {class}`motulator.drive.control.sm.ReferenceGeneratorOnline` class tracks the MTPA, MTPV, and current-limit operating points by similar tracking laws, using the flux map and the incremental inductances. It can be used in place of {class}`motulator.drive.control.sm.ReferenceGenerator`, see the example {doc}`/drive_examples/current_vector/plot_6kw_pmsyrm_sat_cvc`.

```{figure} ../figs/sm_ref_gen.svg
---
name: fig:sm_ref_gen
class: invert-colors-dark
width: 100%
align: center
alt: Reference generation for synchronous machines
---
*Figure 2:* Optimal reference generation for synchronous machines. The MTPA, MTPV, and CL blocks are one-dimensional lookup tables, see the example in [Figure 3](fig:flux_vs_torque). The current reference is needed only in current-vector control.
```

```{figure} ../figs/flux_vs_torque.svg
---
name: fig:flux_vs_torque
class: invert-colors-dark
width: 100%
align: center
alt: Example of optimal reference characteristics
---
*Figure 3:* Example of optimal reference characteristics for a 5.6-kW PM-SyRM.
```
