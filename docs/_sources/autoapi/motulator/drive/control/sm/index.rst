motulator.drive.control.sm
==========================

.. py:module:: motulator.drive.control.sm

.. autoapi-nested-parse::

   Controls for synchronous machine drives.

   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.drive.control.sm.BaseSynchronousMachineControlPars
   motulator.drive.control.sm.CurrentVectorController
   motulator.drive.control.sm.CurrentVectorControllerCfg
   motulator.drive.control.sm.DriveControlSystem
   motulator.drive.control.sm.Feedbacks
   motulator.drive.control.sm.FluxObserver
   motulator.drive.control.sm.FluxVectorController
   motulator.drive.control.sm.FluxVectorControllerCfg
   motulator.drive.control.sm.InverterNonlinearity
   motulator.drive.control.sm.Measurements
   motulator.drive.control.sm.ObserverBasedVHzController
   motulator.drive.control.sm.ObserverBasedVHzControllerCfg
   motulator.drive.control.sm.ObserverOutputs
   motulator.drive.control.sm.PIController
   motulator.drive.control.sm.PWM
   motulator.drive.control.sm.ReferenceGenerator
   motulator.drive.control.sm.ReferenceGeneratorBase
   motulator.drive.control.sm.ReferenceGeneratorOnline
   motulator.drive.control.sm.References
   motulator.drive.control.sm.SaturatedSynchronousMachinePars
   motulator.drive.control.sm.SignalInjectionController
   motulator.drive.control.sm.SpeedController
   motulator.drive.control.sm.SpeedFluxObserver
   motulator.drive.control.sm.SpeedObserver
   motulator.drive.control.sm.SynchronousMachinePars
   motulator.drive.control.sm.VHzControlSystem
   motulator.drive.control.sm.VHzController
   motulator.drive.control.sm.VectorControlSystem
   motulator.drive.control.sm.VectorController


Module Contents
---------------

.. py:class:: BaseSynchronousMachineControlPars

   Bases: :py:obj:`Protocol`


   
   Base class for synchronous machine parameters, as used by the control systems.

   The control systems use the flux map of the machine in rotor coordinates.















   ..
       !! processed by numpydoc !!

   .. py:method:: incr_ind_mat(i_s_dq)

      
      Incremental inductance matrix (H) as a function of the stator current (A).
















      ..
          !! processed by numpydoc !!


   .. py:method:: iterate_i_s_dq(psi_s_dq)

      
      Stator current (A) as a function of the flux linkage (Vs).
















      ..
          !! processed by numpydoc !!


   .. py:method:: psi_s_dq(i_s_dq)

      
      Flux linkage (Vs) as a function of the stator current (A).
















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentVectorController(par, cfg)

   
   Current-vector controller for synchronous machine drives.

   The currents are mapped to the flux linkages by the flux map, and the flux linkages
   are controlled by the 2DOF PI controller or, if `discrete` is True, by the direct
   discrete-time controller. The saliency and the magnetic saturation are thus taken
   into account [#Awa2019a]_.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param cfg: Current-vector controller configuration.
   :type cfg: CurrentVectorControllerCfg

   .. rubric:: References

   .. [#Awa2019a] Awan, Saarakkala, Hinkkanen, "Flux-linkage-based current control of
      saturated synchronous motors," IEEE Trans. Ind. Appl., 2019,
      https://doi.org/10.1109/TIA.2019.2919258















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, i_s_ab, w_M_meas, theta_M_meas)

      
      Get the feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process controller time series.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentVectorControllerCfg

   
   Current-vector controller configuration.

   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*200.
   :type alpha_c: float, optional
   :param alpha_i: Current-control integral-action bandwidth (rad/s), defaults to `alpha_c`. Not
                   used if `discrete` is True.
   :type alpha_i: float | None, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*50 if `sensorless` is True,
                   otherwise 2*pi*400. If `J` is given, the default is divided by sqrt(3), which
                   keeps the speed estimation gain approximately the same.
   :type alpha_o: float | None, optional
   :param alpha_ref: Reference generation bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_ref: float, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed. If None,
               defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` if
               `sensorless` is True (incremental inductances at zero current), otherwise
               ``lambda w_m: 2*pi*15``.
   :type k_o: Callable[[float], float] | None, optional
   :param k_f: PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
               If None, the gain is zero, i.e., the PM-flux linkage is not estimated.
   :type k_f: Callable[[float], float] | None, optional
   :param c_q: Scaling factor of the q-axis flux linkage of the model in the position error
               signal of sensorless operation, in the range 0 < c_q <= 1, defaults to 1. A
               value slightly below 1 gives a margin against an overestimated q-axis
               inductance, see `FluxObserver`.
   :type c_q: float, optional
   :param psi_s_min: Minimum stator flux (Vs). If None, `par.psi_f` is used. It must be positive for
                     machines without PMs.
   :type psi_s_min: float | None, optional
   :param psi_s_max: Maximum stator flux (Vs), defaults to `inf`.
   :type psi_s_max: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_mtpv: MTPV margin, defaults to 0.9.
   :type k_mtpv: float, optional
   :param J: Inertia (kgm²). Defaults to None, meaning the mechanical system model is not
             used in speed estimation.
   :type J: float | None, optional
   :param sensorless: If True, sensorless control is used, defaults to True.
   :type sensorless: bool, optional
   :param online_ref: If True, the online reference generation is used, defaults to False.
   :type online_ref: bool, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional
   :param discrete: If True, the direct discrete-time current controller is used instead of the
                    continuous-time design, defaults to False.
   :type discrete: bool, optional















   ..
       !! processed by numpydoc !!

.. py:class:: DriveControlSystem(inner_ctrl, pwm)

   Bases: :py:obj:`motulator.common.control._base.ConverterControlSystem`\ [\ :py:obj:`C`\ ]


   
   Base class for drive control systems.

   This class extends `ConverterControlSystem` with the parts common to the drive
   control systems: the measurements, the feedback signals, the speed reference, and
   the standby. Subclasses implement the hooks `_get_inner_feedback`,
   `_compute_inner_output`, and `_compute_inner_standby_output`.

   While the gates are blocked (see `set_enable`), the control system is in standby.
   Since the converter voltage is unknown, the inner controller gets no voltage, and
   its observer, if any, runs on its open-circuit model.

   :param inner_ctrl: Inner controller.
   :type inner_ctrl: InnerController
   :param pwm: Pulse-width modulator.
   :type pwm: PWM















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute controller output based on feedback.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute controller output while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(meas)

      
      Get feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_measurement(mdl)

      
      Sample the phase-current and DC-bus voltage sensors.
















      ..
          !! processed by numpydoc !!


   .. py:method:: set_speed_ref(ref_fcn)

      
      Set the external speed reference.

      :param ref_fcn: Speed reference (mechanical rad/s), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


.. py:class:: Feedbacks

   Bases: :py:obj:`motulator.common.control._base.ConverterFeedbacks`, :py:obj:`Protocol`


   
   Protocol defining the required fields for feedback signals.
















   ..
       !! processed by numpydoc !!

.. py:class:: FluxObserver(par, k_theta, k_o, k_f, c_q = 1.0)

   
   Observer for synchronous machines in estimated rotor coordinates.

   This observer estimates the stator flux linkage, the rotor angle, and (optionally)
   the PM-flux linkage. The design is based on [#Hin2018]_ and [#Tuo2018]_. The
   observer gain decouples the electrical and mechanical dynamics and allows placing
   the poles of the corresponding linearized estimation error dynamics. The rotor angle
   is tracked using a position error signal, which is either computed internally from
   the back-EMF-based flux estimation error or supplied externally, e.g., from the
   measured rotor angle. The weight `h` of the external signal, given to
   `compute_output`, selects between these: `h = 0` gives purely model-based
   (sensorless) operation, `h = 1` relies on the external signal alone, and
   intermediate values blend the two. The magnetic saturation is taken into account
   based on the provided machine model. The PM-flux estimate shifts the flux map of the
   model along the d axis by its deviation from `par.psi_f`. The flux estimate starts
   from the flux map at zero current and is corrected and predicted using a
   hold-equivalent discrete-time model, cf. [#Hin2018]_.

   In the internally computed error signal, the q-axis flux linkage of the model is
   scaled by the factor `c_q`. If the model overestimates the q-axis inductance, the
   angle estimate lags the rotor in proportion to the torque. The speed controller
   amplifies the resulting error of the speed estimate, which may cause the speed to
   oscillate at light load. A factor slightly below 1 gives a margin against such an
   error of the model, at the cost of a small angle error under load.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param k_theta: Rotor angle estimation gain (rad/s).
   :type k_theta: float
   :param k_o: Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s).
   :type k_o: Callable[[float], float]
   :param k_f: PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
   :type k_f: Callable[[float], float]
   :param c_q: Scaling factor of the q-axis flux linkage of the model in the internally
               computed position error signal, in the range 0 < c_q <= 1, defaults to 1.
   :type c_q: float, optional

   .. rubric:: References

   .. [#Hin2018] Hinkkanen, Saarakkala, Awan, Mölsä, Tuovinen, "Observers for
      sensorless synchronous motor drives: Framework for design and analysis," IEEE
      Trans. Ind. Appl., 2018, https://doi.org/10.1109/TIA.2018.2858753

   .. [#Tuo2018] Tuovinen, Awan, Kukkola, Saarakkala, Hinkkanen, "Permanent-magnet flux
      adaptation for sensorless synchronous motor drives," Proc. IEEE SLED, 2018,
      https://doi.org/10.1109/SLED.2018.8485899















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_s_ab, i_s_ab, w_M, eps_ext = 0.0, h = 0.0)

      
      Compute the feedback signals for the control system.

      :param u_s_ab: Stator voltage (V) in stator coordinates, averaged over the ongoing sampling
                     period, i.e., from this sampling instant to the next one. If None (unknown
                     voltage, e.g., with blocked gates), the flux estimate follows the current
                     model alone, and the internally computed error signals are zero.
      :type u_s_ab: complex | None
      :param i_s_ab: Stator current (A) in stator coordinates.
      :type i_s_ab: complex
      :param w_M: Mechanical rotor speed (rad/s), typically from the speed observer.
      :type w_M: float
      :param eps_ext: External mechanical position error signal (rad), defaults to 0.
      :type eps_ext: float, optional
      :param h: Weight of `eps_ext` in the range [0, 1], defaults to 0, i.e., the
                model-based error signal is used exclusively.
      :type h: float, optional

      :returns: **out** -- Estimated feedback signals for the control system.
      :rtype: ObserverOutputs















      ..
          !! processed by numpydoc !!


   .. py:method:: initialize(theta_m, i_s_ab)

      
      Initialize the rotor angle estimate and the flux estimate.

      :param theta_m: Electrical rotor angle (rad).
      :type theta_m: float
      :param i_s_ab: Stator current (A) in stator coordinates, which gives the flux estimate
                     through the flux map.
      :type i_s_ab: complex















      ..
          !! processed by numpydoc !!


   .. py:method:: psi_s_dq(i_s)

      
      Flux map of the model, shifted by the PM-flux estimate.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, out)

      
      Update the state estimates.
















      ..
          !! processed by numpydoc !!


.. py:class:: FluxVectorController(par, cfg)

   
   Flux-vector controller for synchronous machine drives.

   This class implements a variant of flux-vector control. Rotor coordinates and
   decoupling between the stator flux and torque channels are used according to
   [#Awa2019b]_. Here, the stator flux magnitude and the electromagnetic torque are
   selected as controllable variables [#Tii2025a]_. The magnetic saturation is taken
   into account [#Var2022]_.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param cfg: Flux-vector controller configuration.
   :type cfg: FluxVectorControllerCfg

   .. rubric:: References

   .. [#Awa2019b] Awan, Hinkkanen, Bojoi, Pellegrino, "Stator-flux-oriented control of
      synchronous motors: A systematic design procedure," IEEE Trans. Ind. Appl., 2019,
      https://doi.org/10.1109/TIA.2019.2927316

   .. [#Tii2025a] Tiitinen, Hinkkanen, Harnefors, "Design framework for sensorless
      control of synchronous machine drives," IEEE Trans. Ind. Electron., 2025,
      https://doi.org/10.1109/TIE.2024.3429650

   .. [#Var2022] Varatharajan, Pellegrino, Armando, "Direct flux vector control of
      synchronous motor drives: Accurate decoupled control with online adaptive maximum
      torque per ampere and maximum torque per volts evaluation," IEEE Trans. Ind.
      Electron., 2022, https://doi.org/10.1109/TIE.2021.3060665















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, i_s_ab, w_M_meas, theta_M_meas)

      
      Get the feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process controller time series.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: FluxVectorControllerCfg

   
   Flux-vector controller configuration.

   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_tau: float, optional
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to `alpha_tau`.
   :type alpha_psi: float | None, optional
   :param alpha_i: Integral-action bandwidth (rad/s), defaults to `alpha_tau`.
   :type alpha_i: float | None, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*50 if `sensorless` is True,
                   otherwise 2*pi*400. If `J` is given, the default is divided by sqrt(3), which
                   keeps the speed estimation gain approximately the same.
   :type alpha_o: float | None, optional
   :param alpha_ref: Bandwidth of the online reference generation (rad/s), used if `online_ref` is
                     True, defaults to 2*pi*100.
   :type alpha_ref: float, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed. If None,
               defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` if
               `sensorless` is True (incremental inductances at zero current), otherwise
               ``lambda w_m: 2*pi*15``.
   :type k_o: Callable[[float], float] | None, optional
   :param k_f: PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
               If None, the gain is zero, i.e., the PM-flux linkage is not estimated.
   :type k_f: Callable[[float], float] | None, optional
   :param c_q: Scaling factor of the q-axis flux linkage of the model in the position error
               signal of sensorless operation, in the range 0 < c_q <= 1, defaults to 1. A
               value slightly below 1 gives a margin against an overestimated q-axis
               inductance, see `FluxObserver`.
   :type c_q: float, optional
   :param psi_s_min: Minimum stator flux (Vs). If None, `par.psi_f` is used. It must be positive for
                     machines without PMs.
   :type psi_s_min: float | None, optional
   :param psi_s_max: Maximum stator flux (Vs), defaults to `inf`.
   :type psi_s_max: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_mtpv: MTPV margin, defaults to 0.85.
   :type k_mtpv: float, optional
   :param J: Inertia (kgm²). Defaults to None, meaning the mechanical system model is not
             used in speed estimation.
   :type J: float | None, optional
   :param sensorless: If True, sensorless control is used, defaults to True.
   :type sensorless: bool, optional
   :param online_ref: If True, the online reference generation is used, defaults to False.
   :type online_ref: bool, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: InverterNonlinearity(t_d = 0.0, u_th = 0.0, sign = np.sign)

   
   Duty-ratio error due to the dead time and the threshold voltages.

   The dead time blanks a leg for `t_d` after each switching instant, and the current
   direction determines the leg state during the blanking. Away from the duty-ratio
   limits, the resulting error is `sign(i)*t_d/(2*T_half)`, where `T_half` is the half
   carrier period. Pulses shorter than the dead time are suppressed, and clamped legs
   have no dead-time error. The threshold voltage `u_th` of the power semiconductor
   devices, assumed equal for the switches and the diodes, causes the voltage drop
   `sign(i)*u_th` in each phase, i.e., the duty-ratio error `sign(i)*u_th/u_dc`, also
   in the clamped legs. The realized duty ratios are `d_abc - d_err`. This model is
   consistent with `motulator.common.model.VoltageSourceConverter`.

   :param t_d: Dead time (s), defaults to 0.
   :type t_d: float, optional
   :param u_th: Threshold voltage (V) of the power semiconductor devices, defaults to 0.
   :type u_th: float, optional
   :param sign: Current-direction function, defaults to `np.sign`. A smooth function may be
                used, matching the converter model, see `motulator.common.utils.SmoothSign`.
   :type sign: Callable[[np.ndarray], np.ndarray], optional

   .. rubric:: Notes

   This switching-cycle averaged model assumes constant duty ratios and currents over a
   carrier period. It does not include transients due to changes in the switching
   commands.















   ..
       !! processed by numpydoc !!

.. py:class:: Measurements

   
   Measured signals.
















   ..
       !! processed by numpydoc !!

.. py:class:: ObserverBasedVHzController(par, cfg)

   
   Observer-based V/Hz controller for synchronous machine drives.

   This class implements sensorless observer-based V/Hz control. Rotor coordinates and
   decoupling between the stator flux and torque channels are used [#Tii2025a]_.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param cfg: Observer-based V/Hz controller configuration.
   :type cfg: ObserverBasedVHzControllerCfg















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Calculate references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute references while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, i_s_ab, w_M_ref)

      
      Get feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process controller time series.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: ObserverBasedVHzControllerCfg

   
   Observer-based V/Hz controller configuration.

   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_psi: float, optional
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*20.
   :type alpha_tau: float, optional
   :param alpha_f: Bandwidth of the low-pass filter of the torque estimate (rad/s), defaults to
                   2*pi*1.
   :type alpha_f: float, optional
   :param alpha_o: Angle estimation pole (rad/s), defaults to 2*pi*200.
   :type alpha_o: float, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed. If None,
               defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` (incremental
               inductances at zero current).
   :type k_o: Callable[[float], float] | None, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_mtpv: MTPV margin, defaults to 0.9.
   :type k_mtpv: float, optional
   :param psi_s_min: Minimum stator flux (Vs). If None, `par.psi_f` is used. It must be positive for
                     machines without PMs.
   :type psi_s_min: float | None, optional
   :param psi_s_max: Maximum stator flux (Vs), defaults to `inf`.
   :type psi_s_max: float, optional
   :param T_s: Sampling period (s), defaults to 250e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: ObserverOutputs

   
   Feedback signals for the control system.
















   ..
       !! processed by numpydoc !!

.. py:class:: PIController(k_p, k_i, k_t = None, u_max = inf)

   
   2DOF PI controller.

   This implements a discrete-time 2DOF PI controller, whose continuous-time
   counterpart is::

       u = k_t*y_ref - k_p*y + (k_i/s)*(y_ref - y) + u_ff

   where `u` is the controller output, `y_ref` is the reference signal, `y` is the
   feedback signal, `u_ff` is the feedforward signal, and `1/s` refers to integration.
   The standard PI controller is obtained by choosing ``k_t = k_p``. The integrator
   anti-windup is implemented based on the realized controller output.

   :param k_p: Proportional gain.
   :type k_p: float
   :param k_i: Integral gain.
   :type k_i: float
   :param k_t: Reference-feedforward gain, defaults to `k_p`.
   :type k_t: float, optional
   :param u_max: Maximum controller output, defaults to `inf`.
   :type u_max: float, optional

   .. rubric:: Notes

   This controller can be used, e.g., as a speed controller. In this case, `y`
   corresponds to the rotor angular speed `w_M` and `u` to the torque reference
   `tau_M_ref`.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(y_ref, y, u_ff = 0.0)

      
      Compute the controller output.

      :param y_ref: Reference signal.
      :type y_ref: float
      :param y: Feedback signal.
      :type y: float
      :param u_ff: Feedforward signal, defaults to 0.
      :type u_ff: float, optional

      :returns: **u** -- Controller output.
      :rtype: float















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, u)

      
      Update the integral state.

      :param T_s: Sampling period (s).
      :type T_s: float
      :param u: Realized (limited) controller output.
      :type u: float















      ..
          !! processed by numpydoc !!


.. py:class:: PWM(method = 'SVPWM', overmodulation = 'MPE', d_err = None, feedforward = True, k_pred = 1.5, d_min = 0.0, single_update = False)

   
   Duty ratios and realized voltage for three-phase carrier-based PWM.

   This computes the duty ratios for space-vector PWM or discontinuous PWM (DPWM)
   [#Hav1999]_, including the overmodulation [#Hav1999b]_. The realized voltage is
   reconstructed from the duty ratios and the measured DC-bus voltage, taking into
   account the computational delay of one sampling period.

   In DPWM, one leg at a time is clamped to the positive or negative DC rail, so that
   each leg stops switching for 120° of the fundamental period in the linear modulation
   range, and the average switching frequency is about 2/3 of the carrier frequency.
   The leg is clamped after the overmodulation, so the voltage is the same as in
   space-vector PWM. The switching losses are minimized if the clamped leg conducts the
   largest current: DPWM1 suits a current in phase with the voltage, DPWM2 a current
   lagging by about 30°, DPWM0 a current leading by about 30°, and DPWM3 a nearly
   reactive current. At the same average switching frequency, DPWM gives a lower
   current ripple than space-vector PWM only in the high modulation range [#Hav1998]_.

   Optionally, the duty-ratio error `d_err` caused by the inverter nonlinearities, such
   as the dead time and the threshold voltages of the power semiconductor devices, is
   taken into account. The realized voltage is corrected for the error using the
   measured currents. By default, the error is also compensated for by feedforward
   using the predicted currents. In DPWM, the clamped leg stays at the rail, and its
   error is compensated for by shifting the other legs.

   Optionally, the duty ratio of a switching leg is limited to the range
   `[d_min, 1 - d_min]`, e.g., due to the gate drivers [#Wel2006]_. A duty ratio in the
   range `(0, d_min)` is rounded to 0 or `d_min`, and in the range `(1 - d_min, 1)` to
   `1 - d_min` or 1, whichever gives the realized duty ratio nearer to that of the
   voltage reference. The limited voltage reference and the realized voltage include
   the minimum pulses.

   :param method: PWM method, defaults to "SVPWM". Valid options are:

                  - "SVPWM": space-vector PWM
                  - "DPWM0": clamping in the 60° segments preceding the peaks of the phase voltage
                    reference
                  - "DPWM1": clamping in the 60° segments centered at the peaks
                  - "DPWM2": clamping in the 60° segments following the peaks
                  - "DPWM3": clamping in the 30° segments from 30° to 60° on both sides of the
                    peaks
   :type method: Literal["SVPWM", "DPWM0", "DPWM1", "DPWM2", "DPWM3"], optional
   :param overmodulation: Overmodulation method, defaults to "MPE". Valid options are:

                          - "MPE": minimum phase error
                          - "MME": minimum magnitude error
                          - "six_step": six-step operation
   :type overmodulation: Literal["MPE", "MME", "six_step"], optional
   :param d_err: Duty-ratio error as a function of the phase currents (A), duty ratios, DC-bus
                 voltage (V), and half carrier period (s), i.e., the realized duty ratios are
                 `d_abc - d_err(i_abc, d_abc, u_dc, T_half)`, defaults to None (no error). See
                 `InverterNonlinearity` for the dead time and the threshold voltages.
   :type d_err: Callable[[np.ndarray, np.ndarray, float, float], np.ndarray], optional
   :param feedforward: Compensate for `d_err` in the duty ratios, defaults to True.
   :type feedforward: bool, optional
   :param k_pred: Prediction factor of the currents for the feedforward compensation, defaults to
                  1.5, which corresponds to the middle of the sampling period in which the duty
                  ratios are applied after the computational delay of one sampling period.
   :type k_pred: float, optional
   :param d_min: Minimum duty ratio of a switching leg, in the range [0, 0.5), defaults to 0 (no
                 limit). The duty ratio applies to a half carrier period, so the shortest pulse
                 is `d_min` times the half carrier period when a leg starts or stops switching
                 and about twice that otherwise.
   :type d_min: float, optional
   :param single_update: Duty ratios are updated once per carrier period, i.e., the half carrier period
                         is `T_s/2`, defaults to False (twice per carrier period, the half carrier period
                         is `T_s`). Must match the system model.
   :type single_update: bool, optional

   .. rubric:: References

   .. [#Hav1999] Hava, Kerkman, Lipo, "Simple analytical and graphical methods for
      carrier-based PWM-VSI drives," IEEE Trans. Power Electron., 1999,
      https://doi.org/10.1109/63.737592

   .. [#Hav1999b] Hava, Sul, Kerkman, Lipo, "Dynamic overmodulation characteristics of
      triangle intersection PWM methods," IEEE Trans. Ind. Appl., 1999,
      https://doi.org/10.1109/28.777199

   .. [#Hav1998] Hava, Kerkman, Lipo, "A high-performance generalized discontinuous PWM
      algorithm," IEEE Trans. Ind. Appl., 1998, https://doi.org/10.1109/28.720446

   .. [#Wel2006] Welchko, Schulz, Hiti, "Effects and compensation of dead-time and
      minimum pulse-width limitations in two-level PWM voltage source inverters," Proc.
      IEEE IAS Annu. Meeting, 2006, https://doi.org/10.1109/IAS.2006.256630















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(T_s, u_c_ref_ab, u_dc, w)

      
      Compute the duty ratios and the corresponding voltage.

      :param T_s: Sampling period (s).
      :type T_s: float
      :param u_c_ref_ab: Converter voltage reference (V) in stationary coordinates.
      :type u_c_ref_ab: complex
      :param u_dc: DC-bus voltage (V).
      :type u_dc: float
      :param w: Angular speed (rad/s) of the synchronous coordinates, at which the currents
                are assumed to rotate in their prediction for the feedforward compensation
                of `d_err`.
      :type w: float

      :returns: * **d_abc** (*list[float]*) -- Duty ratios for the next sampling period.
                * **u_c_ab** (*complex*) -- Voltage (V) in stationary coordinates corresponding to the duty ratios
                  `d_abc`, i.e., the limited voltage reference with the duty-ratio error
                  compensation (if used) included.















      ..
          !! processed by numpydoc !!


   .. py:method:: get_realized_voltages(i_c_ab, u_dc)

      
      Get the realized voltages.

      This method is to be called at the sampling instant before the next duty ratios
      are computed, and a computational delay of one sampling period is assumed. The
      voltages are reconstructed from the duty ratios of the previous and the ongoing
      sampling periods and the measured DC-bus voltage, i.e., the variations of the
      DC-bus voltage and of the currents within the periods are not known. The
      measured currents are also stored for the feedforward compensation of the next
      duty ratios, so this method is called also while the gates are blocked.

      :param i_c_ab: Measured converter current (A) in stationary coordinates.
      :type i_c_ab: complex
      :param u_dc: Measured DC-bus voltage (V).
      :type u_dc: float

      :returns: * **u_c_ab_zoh** (*complex*) -- Realized converter voltage (V) of the ongoing sampling period in stationary
                  coordinates.
                * **u_c_ab** (*complex*) -- Realized converter voltage (V) averaged over the previous and the ongoing
                  sampling periods in stationary coordinates.















      ..
          !! processed by numpydoc !!


   .. py:method:: six_step_overmodulation(u_c_ref_ab, u_dc)
      :staticmethod:


      
      Overmodulation up to six-step operation.

      This method modifies the angle of the voltage reference vector in the
      overmodulation region such that the six-step operation is reached [#Bol1997]_.

      :param u_c_ref_ab: Converter voltage reference (V) in stationary coordinates.
      :type u_c_ref_ab: complex
      :param u_dc: DC-bus voltage (V).
      :type u_dc: float

      :returns: **u_c_ref_ab** -- Modified converter voltage reference (V) in stationary coordinates.
      :rtype: complex

      .. rubric:: References

      .. [#Bol1997] Bolognani, Zigliotto, "Novel digital continuous control of SVM
         inverters in the overmodulation range," IEEE Trans. Ind. Appl., 1997,
         https://doi.org/10.1109/28.568019















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, d_abc)

      
      Store the next duty ratios and the ongoing half carrier period.
















      ..
          !! processed by numpydoc !!


.. py:class:: ReferenceGenerator(par, i_s_max, psi_s_min, psi_s_max, k_u, k_mtpv, alpha_ref)

   Bases: :py:obj:`ReferenceGeneratorBase`


   
   Optimal feedforward reference generator for synchronous machines.

   This class computes the optimal flux, limited torque, and current references from a
   given torque reference. The MTPA locus as well as the current, voltage, and MTPV
   limits are taken into account. This class can be used also for a saturated machine
   model. The flux and torque references are computed using precomputed lookup tables
   [#Mey2006]_, [#Awa2018]_. The current reference is generated dynamically using a
   tracking law [#Sar2026]_, needed only for current-vector control.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param psi_s_min: Minimum stator flux (Vs). If None, `par.psi_f` is used. It must be positive for
                     machines without PMs.
   :type psi_s_min: float | None
   :param psi_s_max: Maximum stator flux (Vs).
   :type psi_s_max: float
   :param k_u: Voltage utilization factor.
   :type k_u: float
   :param k_mtpv: MTPV margin.
   :type k_mtpv: float
   :param alpha_ref: Bandwidth of the current-reference tracking (rad/s), needed only for
                     current-vector control. It should be well below the sampling frequency to
                     maintain a numerical margin.
   :type alpha_ref: float

   .. rubric:: References

   .. [#Mey2006] Meyer, Böcker, "Optimum control for interior permanent magnet
      synchronous motors (IPMSM) in constant torque and flux weakening range," Proc.
      EPE-PEMC, 2006, https://doi.org/10.1109/EPEPEMC.2006.4778413

   .. [#Awa2018] Awan, Song, Saarakkala, Hinkkanen, "Optimal torque control of
      saturated synchronous motors: Plug-and-play method," IEEE Trans. Ind. Appl.,
      2018, https://doi.org/10.1109/TIA.2018.2862410

   .. [#Sar2026] Sarén, Hartikainen, Piippo, Hinkkanen, "Decoupled online feedforward
      generation of optimal references for saturated synchronous machine drives," 2026,
      https://arxiv.org/abs/2607.08528















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_flux_and_torque_refs(tau_M_ref, w_m, u_dc)

      
      Compute the flux and torque reference signals.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param w_m: Electrical angular speed (rad/s).
      :type w_m: float
      :param u_dc: DC-bus voltage (V).
      :type u_dc: float

      :returns: Flux and torque reference signals.
      :rtype: tuple[float, float]















      ..
          !! processed by numpydoc !!


.. py:class:: ReferenceGeneratorBase(par, psi_s_min, psi_s_max, k_u, k_mtpv, alpha_ref)

   
   Base class for the reference generators of synchronous machines.

   The base class holds the flux limits and the current reference, which is a state
   driven toward the flux and torque references by a tracking law [#Sar2026]_. The
   current reference is needed only for current-vector control. The parameters are
   described in `ReferenceGenerator`.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(tau_M_ref)

      
      Get the current reference, needed only for current-vector control.

      :param tau_M_ref: Limited torque reference (Nm), whose sign gives the sign of the q-axis
                        current.
      :type tau_M_ref: float

      :returns: Stator current reference (A) in rotor coordinates.
      :rtype: complex















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s)

      
      Update the current-reference state.

      :param T_s: Sampling period (s).
      :type T_s: float















      ..
          !! processed by numpydoc !!


.. py:class:: ReferenceGeneratorOnline(par, i_s_max, psi_s_min, psi_s_max, k_u, k_mtpv, alpha_ref)

   Bases: :py:obj:`ReferenceGeneratorBase`


   
   Optimal feedforward online reference generator for synchronous machines.

   This class tracks online in a feedforward manner the optimal flux, limited torque,
   and current references from a given torque reference [#Sar2026]_. The MTPA locus as
   well as the current, voltage, and MTPV limits are taken into account. This class can
   be used also for a saturated machine model. The current reference is only needed for
   current-vector control.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param psi_s_min: Minimum stator flux (Vs). If None, `par.psi_f` is used. It must be positive for
                     machines without PMs.
   :type psi_s_min: float | None
   :param psi_s_max: Maximum stator flux (Vs).
   :type psi_s_max: float
   :param k_u: Voltage utilization factor.
   :type k_u: float
   :param k_mtpv: MTPV margin.
   :type k_mtpv: float
   :param alpha_ref: Bandwidth of the reference tracking (rad/s).
   :type alpha_ref: float















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_flux_and_torque_refs(tau_M_ref, w_m, u_dc)

      
      Compute flux and torque references.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param w_m: Electrical angular speed (rad/s).
      :type w_m: float
      :param u_dc: DC-bus voltage (V).
      :type u_dc: float

      :returns: Flux and torque reference signals.
      :rtype: tuple[float, float]















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s)

      
      Update the tracking states.
















      ..
          !! processed by numpydoc !!


.. py:class:: References

   
   Reference signals of the drive controllers.
















   ..
       !! processed by numpydoc !!

.. py:class:: SaturatedSynchronousMachinePars

   Bases: :py:obj:`BaseSynchronousMachinePars`, :py:obj:`BaseSynchronousMachineControlPars`


   
   Parameters of a saturated synchronous machine.

   The magnetic model is given as a current map (current as a function of the flux
   linkage), as a flux map (flux linkage as a function of the current), or as both. The
   machine model uses the current map, and the control methods use the flux map. The
   class also provides the incremental inductance matrix, which can be used in control
   and optimal reference generation.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param R_s: Stator resistance (Ω).
   :type R_s: float
   :param i_s_dq_fcn: Stator current (A) as a function of the stator flux linkage (Vs), needed in the
                      machine model.
   :type i_s_dq_fcn: Callable[[complex], complex], optional
   :param psi_s_dq_fcn: Stator flux linkage (Vs) as a function of the stator current (A), needed in the
                        control methods and for the control loci. It should be differentiable if
                        incremental inductances are used.
   :type psi_s_dq_fcn: Callable[[complex], complex], optional
   :param G_c: Core-loss conductance (S), connected between the stator resistance and the
               magnetic model, defaults to 0 (no core losses).
   :type G_c: float, optional

   .. rubric:: Notes

   The magnetic model is lossless if the current is the gradient of `W` with respect to
   the real and imaginary parts of the flux linkage, where `W` is the field energy
   multiplied by 2/3. The current map then fulfills the reciprocity condition
   ``di_d/dpsi_q = di_q/dpsi_d``. Similarly, the flux map is the gradient of the
   co-energy with respect to the real and imaginary parts of the current. These
   conditions are not checked. The maps in `motulator.drive.gradnet` fulfill them.

   The PM-flux linkage `psi_f` is the d-axis flux linkage at zero current, computed
   from the map. A value below 1 mVs is set to zero, and the control methods then
   treat the machine as one without permanent magnets.















   ..
       !! processed by numpydoc !!

   .. py:method:: i_s_dq(psi_s_dq)

      
      Current (A) as a function of the flux linkage (Vs).
















      ..
          !! processed by numpydoc !!


   .. py:method:: incr_ind_mat(i_s_dq)

      
      Incremental inductance matrix (H).
















      ..
          !! processed by numpydoc !!


   .. py:method:: iterate_i_s_dq(psi_s_dq)

      
      Compute the current from the flux linkage.

      The current map is used if available. Otherwise, the current is computed
      iteratively from the flux map using a root-finding algorithm, which is less
      efficient but may be convenient in some special cases.















      ..
          !! processed by numpydoc !!


   .. py:method:: magnetic_map(psi_s_dq, exp_j_theta_m)

      
      Magnetic map.
















      ..
          !! processed by numpydoc !!


   .. py:method:: psi_s_dq(i_s_dq)

      
      Flux linkage (Vs) as a function of the stator current (A).
















      ..
          !! processed by numpydoc !!


.. py:class:: SignalInjectionController(par, cfg, U_inj = 250, N_inj = 1)

   Bases: :py:obj:`motulator.drive.control._sm_current_vector.CurrentVectorController`


   
   Sensorless controller with signal injection for synchronous machine drives.

   This class implements a square-wave signal injection for low-speed operation
   according to [#Kim2012]_. Cross-saturation errors are compensated for using flux
   maps [#You2018]_. A related adjustable-frequency method is presented in [#Yu2022]_.
   If the inertia of the mechanical system is provided, the speed is estimated using
   the speed observer based on the mechanical model [#Kim2003]_, otherwise the
   phase-locked loop is used.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param cfg: Current-vector controller configuration, with `discrete` False. The drive is
               always sensorless, and the fields `sensorless`, `k_o`, and `k_f` are not used.
   :type cfg: CurrentVectorControllerCfg
   :param U_inj: Injected voltage amplitude (V), defaults to 250.
   :type U_inj: float, optional
   :param N_inj: Number of sampling periods per injection voltage half-period, defaults to 1. The
                 injection frequency is ``1/(2*N_inj*cfg.T_s)``. Reducing this frequency requires
                 reducing `cfg.alpha_o` accordingly.
   :type N_inj: int, optional

   .. rubric:: References

   .. [#Kim2012] Kim, Ha, Sul, "PWM switching frequency signal injection sensorless
      method in IPMSM," IEEE Trans. Ind. Appl., 2012,
      https://doi.org/10.1109/TIA.2012.2210175

   .. [#You2018] Yousefi-Talouki, Pescetto, Pellegrino, Boldea, "Combined active flux
      and high-frequency injection methods for sensorless direct-flux vector control of
      synchronous reluctance machines," IEEE Trans. Power Electron., 2018,
      https://doi.org/10.1109/TPEL.2017.2697209

   .. [#Yu2022] Yu, Wang, "Position sensorless control of IPMSM using adjustable
      frequency setting square-wave voltage injection," IEEE Trans. Power Electron.,
      2022, https://doi.org/10.1109/TPEL.2022.3179611

   .. [#Kim2003] Kim, Harke, Lorenz, "Sensorless control of interior permanent-magnet
      machine drives with zero-phase lag position estimation," IEEE Trans. Ind. Appl.,
      2003, https://doi.org/10.1109/TIA.2003.818966















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute the references, including the injected d-axis voltage.
















      ..
          !! processed by numpydoc !!


.. py:class:: SpeedController(J, alpha_s, alpha_i = None, tau_M_max = inf)

   Bases: :py:obj:`motulator.common.control._controllers.PIController`


   
   2DOF PI speed controller.

   The gains are computed from the reference-tracking bandwidth and the inertia
   estimate.

   :param J: Inertia estimate of the mechanical system (kgm²).
   :type J: float
   :param alpha_s: Reference-tracking bandwidth (rad/s).
   :type alpha_s: float
   :param alpha_i: Integral-action bandwidth (rad/s), defaults to `alpha_s`.
   :type alpha_i: float, optional
   :param tau_M_max: Maximum motor torque (Nm), defaults to `inf`.
   :type tau_M_max: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: SpeedFluxObserver(par, alpha_o, T_s, k_o, k_f, J = None, c_q = 1.0)

   
   Flux observer with speed estimation.

   This observer estimates the stator flux linkage, the rotor angle, and the rotor
   speed. The flux linkage and the rotor angle are estimated as in
   :class:`FluxObserver`, and the rotor speed by :class:`SpeedObserver`. If the inertia
   of the mechanical system is provided, the observer also estimates the load torque,
   to avoid the lag in the speed estimate.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param alpha_o: Speed estimation pole (rad/s).
   :type alpha_o: float
   :param T_s: Sampling period (s). The poles of the ideal sensored estimation-error dynamics
               are placed at ``exp(-alpha_o*T_s)``.
   :type T_s: float
   :param k_o: Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s).
   :type k_o: Callable[[float], float]
   :param k_f: PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
   :type k_f: Callable[[float], float]
   :param J: Inertia of the mechanical system (kgm²). Defaults to None, which means the
             mechanical system model is not used.
   :type J: float | None, optional
   :param c_q: Scaling factor of the q-axis flux linkage of the model in the internally
               computed position error signal, defaults to 1, see :class:`FluxObserver`.
   :type c_q: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: catch(delta_i_s_ab, i_s_ab, T_s)

      
      Initialize the estimates from the current response to a zero-voltage period.

      The back-EMF drives the current along the negative q axis of the rotor, which
      gives the rotor angle and the speed magnitude (a flying start, cf. [#Tan2009]_),
      the direction of rotation being taken from the speed estimate. The resistive
      voltage drop and the cross-coupling of the current are neglected.

      This method is called by `compute_output` at the first sampling instant with a
      known voltage after unknown ones. The period is the last of them, in which the
      control system applies the zero voltage vector after the release of the gates
      (see `VectorControlSystem`).

      :param delta_i_s_ab: Change of the stator current (A) over the period, in stator coordinates.
      :type delta_i_s_ab: complex
      :param i_s_ab: Stator current (A) at the end of the period, in stator coordinates.
      :type i_s_ab: complex
      :param T_s: Length of the period (s).
      :type T_s: float

      :returns: True if the estimates were initialized, False if the back-EMF estimate does
                not exceed the resistive voltage drop of the current (standstill, or a
                current that has not decayed) or the machine has no magnets.
      :rtype: bool

      .. rubric:: References

      .. [#Tan2009] Taniguchi, Mochiduki, Yamakawa, Wakao, Kondo, Yoneyama, "Starting
         procedure of rotational sensorless PMSM in the rotating condition," IEEE
         Trans. Ind. Appl., 2009, https://doi.org/10.1109/TIA.2008.2009496















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_output(u_s_ab, i_s_ab, eps_ext = 0.0, h = 0.0)

      
      Compute the feedback signals for the control system.

      :param u_s_ab: Stator voltage (V) in stator coordinates, or None if unknown, see
                     :class:`FluxObserver`. When the voltage is known again, the estimates are
                     initialized with a flying start, unless `h` = 1, see `catch`.
      :type u_s_ab: complex | None
      :param i_s_ab: Stator current (A) in stator coordinates.
      :type i_s_ab: complex
      :param eps_ext: External mechanical position error signal (rad), defaults to 0.
      :type eps_ext: float, optional
      :param h: Weight of `eps_ext` in the range [0, 1], defaults to 0, i.e., the
                model-based error signal is used exclusively.
      :type h: float, optional

      :returns: **out** -- Estimated feedback signals for the control system.
      :rtype: ObserverOutputs















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, out)

      
      Update the state estimates.
















      ..
          !! processed by numpydoc !!


   .. py:property:: w_M
      :type: float


      
      Mechanical angular rotor speed estimate (rad/s), also an initial value.
















      ..
          !! processed by numpydoc !!


.. py:class:: SpeedObserver(k_w, k_tau, J)

   
   Speed observer.

   This observer estimates the mechanical rotor speed from an error signal. If the
   inertia of the mechanical system is provided, the observer also uses the mechanical
   model and estimates the load torque, which avoids the lag in the speed estimate
   [#Lor1991]_.

   :param k_w: Speed-estimation gain (rad/s or (rad/s)² for induction machines or for
               synchronous machines, respectively).
   :type k_w: float
   :param k_tau: Load-torque estimation gain (Nm or Nm/s for induction machines or for
                 synchronous machines, respectively).
   :type k_tau: float
   :param J: Inertia of the mechanical system (kgm²). If None, the load torque estimation is
             not used.
   :type J: float | None

   .. rubric:: References

   .. [#Lor1991] Lorenz, Van Patten, "High-resolution velocity estimation for
      all-digital, AC servo drives," IEEE Trans. Ind. Appl., 1991,
      https://doi.org/10.1109/28.85485















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output()

      
      Compute outputs.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, eps, tau_M = 0.0)

      
      Update mechanical state estimates.

      :param T_s: Sampling period (s).
      :type T_s: float
      :param eps: Estimation error signal: mechanical speed (rad/s) or mechanical position
                  (rad) for induction machines or synchronous machines, respectively.
      :type eps: float
      :param tau_M: Electromagnetic torque estimate (Nm), defaults to 0.
      :type tau_M: float, optional















      ..
          !! processed by numpydoc !!


.. py:class:: SynchronousMachinePars

   Bases: :py:obj:`BaseSynchronousMachinePars`, :py:obj:`BaseSynchronousMachineControlPars`


   
   Synchronous machine parameters, without saturation.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param R_s: Stator resistance (Ω).
   :type R_s: float
   :param L_d: d-axis inductance (H).
   :type L_d: float
   :param L_q: q-axis inductance (H).
   :type L_q: float
   :param psi_f: Permanent-magnet flux linkage (Vs).
   :type psi_f: float
   :param G_c: Core-loss conductance (S), connected between the stator resistance and the
               magnetic model, defaults to 0 (no core losses).
   :type G_c: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: i_s_dq(psi_s_dq)

      
      Current (A) as a function of the flux linkage (Vs).
















      ..
          !! processed by numpydoc !!


   .. py:method:: incr_ind_mat(i_s_dq)

      
      Incremental inductance matrix (H).
















      ..
          !! processed by numpydoc !!


   .. py:method:: iterate_i_s_dq(psi_s_dq)

      
      Compute the current from the flux linkage in closed form.
















      ..
          !! processed by numpydoc !!


   .. py:method:: magnetic_map(psi_s_dq, exp_j_theta_m)

      
      Magnetic map.
















      ..
          !! processed by numpydoc !!


   .. py:method:: psi_s_dq(i_s_dq)

      
      Flux linkage (Vs) as a function of the stator current (A).
















      ..
          !! processed by numpydoc !!


.. py:class:: VHzControlSystem(inner_ctrl, slew_rate = inf, pwm = None)

   Bases: :py:obj:`DriveControlSystem`\ [\ :py:obj:`VHzController`\ ]


   
   V/Hz control system.

   :param inner_ctrl: V/Hz controller.
   :type inner_ctrl: VHzController
   :param slew_rate: Slew rate (mechanical rad/s**2) for the speed reference, defaults to `inf`.
   :type slew_rate: float, optional
   :param pwm: Pulse-width modulator, defaults to `PWM(overmodulation="MME")`.
   :type pwm: PWM, optional















   ..
       !! processed by numpydoc !!

.. py:class:: VHzController

   Bases: :py:obj:`motulator.common.control._base.InnerController`, :py:obj:`Protocol`


   
   Protocol defining the interface for V/Hz controllers.

   The attribute `T_s` is the sampling period (s), which the rate limiter of the speed
   reference uses.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute control output from feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute control output while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, i_s_ab, w_M_ref)

      
      Get feedback signals from measurements, `u_s_ab` None if unknown.
















      ..
          !! processed by numpydoc !!


.. py:class:: VectorControlSystem(inner_ctrl, speed_ctrl = None, pwm = None)

   Bases: :py:obj:`DriveControlSystem`\ [\ :py:obj:`VectorController`\ ]


   
   Vector control system.

   The inner controller (e.g., current-vector or flux-vector control) gets the torque
   reference, either directly or from the speed controller.

   In standby, the inner controller computes its output for zero torque, and the speed
   controller is not updated. A sensorless drive stays in standby with the zero voltage
   vector also at the first sampling instant after the release of the gates. Due to the
   computational delay, the first two sampling periods are then zero-voltage periods,
   and the observer of a synchronous machine catches the rotating machine from the
   current response to the first one (a flying start).

   :param inner_ctrl: Vector controller whose input is the torque reference.
   :type inner_ctrl: VectorController
   :param speed_ctrl: Speed controller. If None (default), torque-control mode is used.
   :type speed_ctrl: SpeedController | PIController | None, optional
   :param pwm: Pulse-width modulator, defaults to `PWM()`.
   :type pwm: PWM, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute controller output based on feedback.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_measurement(mdl)

      
      Sample the sensors, the speed and position sensors if the drive has them.
















      ..
          !! processed by numpydoc !!


   .. py:method:: modulate(T_s, u_ref, fbk)

      
      Compute the duty ratios, the zero vector in standby if sensorless.
















      ..
          !! processed by numpydoc !!


   .. py:method:: set_speed_ref(ref_fcn)

      
      Set the external speed reference for speed-control mode.

      :param ref_fcn: Speed reference (mechanical rad/s), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


   .. py:method:: set_torque_ref(ref_fcn)

      
      Set the external torque reference for torque-control mode.

      :param ref_fcn: Torque reference (Nm), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update controller states.
















      ..
          !! processed by numpydoc !!


.. py:class:: VectorController

   Bases: :py:obj:`motulator.common.control._base.InnerController`, :py:obj:`Protocol`


   
   Protocol defining the interface for vector controllers.

   The attribute `sensorless` is True if the rotor speed and angle are estimated
   instead of measured.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute control output from feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, i_s_ab, w_M_meas, theta_M_meas)

      
      Get feedback signals from measurements, `u_s_ab` None if unknown.
















      ..
          !! processed by numpydoc !!


