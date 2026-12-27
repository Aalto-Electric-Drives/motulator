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

   motulator.drive.control.sm.BaseCurrentReferenceGenerator
   motulator.drive.control.sm.BaseFluxReferenceGenerator
   motulator.drive.control.sm.BaseSynchronousMachineControlPars
   motulator.drive.control.sm.ControlLaw
   motulator.drive.control.sm.CurrentController
   motulator.drive.control.sm.CurrentVectorController
   motulator.drive.control.sm.DiscreteCurrentController
   motulator.drive.control.sm.DriveControlSystem
   motulator.drive.control.sm.Feedbacks
   motulator.drive.control.sm.FluxObserver
   motulator.drive.control.sm.FluxTorqueController
   motulator.drive.control.sm.FluxTorqueControllerBase
   motulator.drive.control.sm.FluxTorqueFeedbacks
   motulator.drive.control.sm.FluxVectorController
   motulator.drive.control.sm.InverterNonlinearity
   motulator.drive.control.sm.Measurements
   motulator.drive.control.sm.Observer
   motulator.drive.control.sm.ObserverBasedVHzController
   motulator.drive.control.sm.ObserverOutputs
   motulator.drive.control.sm.PIController
   motulator.drive.control.sm.PWM
   motulator.drive.control.sm.ReferenceGenerator
   motulator.drive.control.sm.ReferenceGeneratorBase
   motulator.drive.control.sm.ReferenceGeneratorOnline
   motulator.drive.control.sm.References
   motulator.drive.control.sm.SaturatedSynchronousMachinePars
   motulator.drive.control.sm.SignalInjectionObserver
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

.. py:class:: BaseCurrentReferenceGenerator

   Bases: :py:obj:`Protocol`


   
   Interface of the current reference generators.

   These generators are used in current-vector control. The method
   `compute_current_ref` is called before the control law and `update` after it. A
   generator may have states, so every controller needs its own.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(tau_M_ref, fbk)

      
      Compute the current reference.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals, given by the observer.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the stator current reference `i_s` in the controller
                coordinates and the limited torque reference `tau_M`, which the speed
                controller needs for its anti-windup.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


.. py:class:: BaseFluxReferenceGenerator

   Bases: :py:obj:`Protocol`


   
   Interface of the flux and torque reference generators.

   These generators are used in flux-vector control and observer-based V/Hz control.
   The method `compute_flux_and_torque_refs` is called before the control law and
   `update` after it. A generator may have states, so every controller needs its own.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_flux_and_torque_refs(tau_M_ref, fbk)

      
      Compute the flux and torque references.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals, given by the observer.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the stator flux magnitude reference `psi_s` and the
                limited torque reference `tau_M`, which the speed controller needs for its
                anti-windup.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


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


.. py:class:: ControlLaw

   Bases: :py:obj:`Protocol`


   
   Interface of the control laws of the vector controllers.

   The control laws are, e.g., current controllers and flux and torque controllers.
   They get the reference signals `ref` from the reference generator and the feedback
   signals `fbk` from the observer. The sampling period is `ref.T_s`, and the realized
   voltage, e.g., for the anti-windup, is `fbk.u_s` in drives and `fbk.u_c` in grid
   converters. At every sampling instant, `compute_output` is called before the
   modulation and `update` after it. A control law may have states, so every controller
   needs its own. A control law designed for a sampling period has it as the attribute
   `T_s`, which must equal that of the controller.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(ref, fbk)

      
      Compute the voltage reference (V) in the controller coordinates.
















      ..
          !! processed by numpydoc !!


   .. py:property:: k_comp
      :type: float


      
      Angle-advance factor, see :class:`ConverterControlSystem`.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentController(par, alpha_c = 2 * pi * 200, alpha_i = None)

   
   2DOF PI current controller for synchronous machines.

   The currents are mapped to the flux linkages by the flux map, and the flux linkages
   are controlled. The saliency and the magnetic saturation are thus taken into account
   [#Awa2019a]_.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*200.
   :type alpha_c: float, optional
   :param alpha_i: Integral-action bandwidth (rad/s), defaults to `alpha_c`.
   :type alpha_i: float, optional

   .. rubric:: References

   .. [#Awa2019a] Awan, Saarakkala, Hinkkanen, "Flux-linkage-based current control of
      saturated synchronous motors," IEEE Trans. Ind. Appl., 2019,
      https://doi.org/10.1109/TIA.2019.2919258















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(ref, fbk)

      
      Compute the voltage reference from the current reference.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentVectorController(par, reference_gen, current_ctrl = None, observer = None, T_s = 0.000125)

   
   Current-vector controller for synchronous machine drives.

   :param par: Machine model parameters for the default parts.
   :type par: BaseSynchronousMachineControlPars
   :param reference_gen: Current reference generator, e.g., :class:`ReferenceGenerator`.
   :type reference_gen: BaseCurrentReferenceGenerator
   :param current_ctrl: Current controller, defaults to :class:`CurrentController`.
   :type current_ctrl: ControlLaw, optional
   :param observer: Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
   :type observer: Observer[ObserverOutputs], optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas)

      
      Get the feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:property:: k_comp
      :type: float


      
      Angle-advance factor of the current controller.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process controller time series.
















      ..
          !! processed by numpydoc !!


   .. py:property:: sensorless
      :type: bool


      
      True if the rotor speed and angle are estimated instead of measured.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: DiscreteCurrentController(par, alpha_c = 2 * pi * 200, T_s = 0.000125)

   
   Direct discrete-time current controller for synchronous machines.

   The flux linkages are controlled as in :class:`CurrentController`, but the
   controller is designed directly in discrete time [#Awa2019a]_, which allows a higher
   bandwidth compared with the sampling frequency.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*200.
   :type alpha_c: float, optional
   :param T_s: Sampling period (s) of the controller, used in the design, defaults to 125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(ref, fbk)

      
      Compute the voltage reference from the current reference.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


.. py:class:: DriveControlSystem(inner_ctrl, pwm)

   Bases: :py:obj:`motulator.common.control._base.ConverterControlSystem`\ [\ :py:obj:`C`\ ]


   
   Base class for drive control systems.

   This class extends `ConverterControlSystem` with the parts common to the drive
   control systems: the measurements, the feedback signals, the speed reference, and
   the standby. Subclasses implement the methods `_get_inner_feedback` and
   `_compute_inner_output`.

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


   
   Required fields of the feedback signals.
















   ..
       !! processed by numpydoc !!

.. py:class:: FluxObserver(par, k_theta, k_o, k_f, c_q = 1.0)

   
   Observer for synchronous machines in estimated rotor coordinates.

   This observer estimates the stator flux linkage, the rotor angle, and optionally the
   PM-flux linkage [#Hin2018]_, [#Tuo2018]_. The observer gain decouples the electrical
   and mechanical dynamics. The rotor angle estimate is driven by the model-based
   position error signal, by an external one (e.g., from the measured rotor angle), or
   by their weighted sum, see `compute_output`. The magnetic saturation is taken into
   account by the flux map of the model.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param k_theta: Rotor angle estimation gain (rad/s).
   :type k_theta: float
   :param k_o: Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s).
   :type k_o: Callable[[float], float]
   :param k_f: PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
   :type k_f: Callable[[float], float]
   :param c_q: Scaling factor of the q-axis flux linkage of the model in the internally
               computed position error signal, in the range 0 < c_q <= 1, defaults to 1. A
               value slightly below 1 gives a margin against an overestimated q-axis
               inductance.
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


.. py:class:: FluxTorqueController(par, alpha_tau = 2 * pi * 100, alpha_psi = None, alpha_i = None)

   Bases: :py:obj:`motulator.drive.control._common.FluxTorqueControllerBase`


   
   Flux and torque controller for synchronous machines.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_tau: float, optional
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to `alpha_tau`.
   :type alpha_psi: float, optional
   :param alpha_i: Integral-action bandwidth (rad/s), defaults to `alpha_tau`.
   :type alpha_i: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(ref, fbk)

      
      Compute the voltage reference from the flux and torque references.
















      ..
          !! processed by numpydoc !!


.. py:class:: FluxTorqueControllerBase(n_p, alpha_tau, alpha_psi, alpha_i)

   
   Base class of the flux and torque controllers.

   The stator flux magnitude and the electromagnetic torque are controlled in the
   directions that decouple the two channels. The directions depend on the auxiliary
   current, which the machine-specific subclasses compute in `compute_output` and pass
   to `_compute_voltage_ref`.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param alpha_tau: Torque-control bandwidth (rad/s).
   :type alpha_tau: float
   :param alpha_psi: Flux-control bandwidth (rad/s), equal to `alpha_tau` if None.
   :type alpha_psi: float | None
   :param alpha_i: Integral-action bandwidth (rad/s), equal to `alpha_tau` if None.
   :type alpha_i: float | None















   ..
       !! processed by numpydoc !!

   .. py:method:: update(ref, fbk)

      
      Update the integral states.
















      ..
          !! processed by numpydoc !!


.. py:class:: FluxTorqueFeedbacks

   Bases: :py:obj:`Protocol`


   
   Feedback signals of the flux and torque controller.
















   ..
       !! processed by numpydoc !!

.. py:class:: FluxVectorController(par, reference_gen, flux_torque_ctrl = None, observer = None, T_s = 0.000125)

   
   Flux-vector controller for synchronous machine drives.

   This class implements a variant of flux-vector control. Rotor coordinates and
   decoupling between the stator flux and torque channels are used according to
   [#Awa2019b]_. Here, the stator flux magnitude and the electromagnetic torque are
   selected as controllable variables [#Tii2025a]_. The magnetic saturation is taken
   into account [#Var2022]_.

   :param par: Machine model parameters for the default parts.
   :type par: BaseSynchronousMachineControlPars
   :param reference_gen: Flux and torque reference generator, e.g., :class:`ReferenceGenerator`.
   :type reference_gen: BaseFluxReferenceGenerator
   :param flux_torque_ctrl: Flux and torque controller, defaults to :class:`FluxTorqueController`.
   :type flux_torque_ctrl: ControlLaw, optional
   :param observer: Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
   :type observer: Observer[ObserverOutputs], optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional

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


   .. py:method:: get_feedback(u_c_ab, meas)

      
      Get the feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:property:: k_comp
      :type: float


      
      Angle-advance factor of the flux and torque controller.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process controller time series.
















      ..
          !! processed by numpydoc !!


   .. py:property:: sensorless
      :type: bool


      
      True if the rotor speed and angle are estimated instead of measured.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: InverterNonlinearity(t_d = 0.0, u_th = 0.0, sign = np.sign)

   
   Duty-ratio error due to the dead time and the threshold voltages.

   Away from the duty-ratio limits, the dead time `t_d` causes the duty-ratio error
   `sign(i)*t_d/(2*T_half)`, where `T_half` is the half carrier period, and the
   threshold voltage `u_th` of the power semiconductor devices the error
   `sign(i)*u_th/u_dc` [#Cho1996]_. The realized duty ratios are `d_abc - d_err`,
   consistent with `motulator.common.model.VoltageSourceConverter`. The model is
   averaged over a carrier period.

   :param t_d: Dead time (s), defaults to 0.
   :type t_d: float, optional
   :param u_th: Threshold voltage (V) of the power semiconductor devices, defaults to 0.
   :type u_th: float, optional
   :param sign: Current-direction function, defaults to `np.sign`. A smooth function may be
                used, matching the converter model, see `motulator.common.utils.SmoothSign`.
   :type sign: Callable[[np.ndarray], np.ndarray], optional

   .. rubric:: References

   .. [#Cho1996] Choi, Sul, "Inverter output voltage synthesis using novel dead time
      compensation," IEEE Trans. Power Electron., 1996,
      https://doi.org/10.1109/63.486169















   ..
       !! processed by numpydoc !!

.. py:class:: Measurements

   
   Measured signals.
















   ..
       !! processed by numpydoc !!

.. py:class:: Observer

   Bases: :py:obj:`Protocol`


   
   Interface of the observers of the vector controllers.

   The type parameter is the type of the output signals, which is `ObserverOutputs` of
   the machine type or its subclass. At every sampling instant, `compute_output` is
   called before the control law and `update` after it. An observer has states, so
   every controller needs its own. An observer designed for a sampling period has it as
   the attribute `T_s`, which must equal that of the controller.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_c_ab, meas)

      
      Compute the feedback signals for the control system.

      :param u_c_ab: Converter voltage (V) in stationary coordinates, averaged over the ongoing
                     sampling period, or None if unknown (e.g., with blocked gates).
      :type u_c_ab: complex | None
      :param meas: Measured signals.
      :type meas: Measurements

      :returns: **out** -- Feedback signals for the control system.
      :rtype: Out















      ..
          !! processed by numpydoc !!


   .. py:property:: sensorless
      :type: bool


      
      True if the rotor speed and angle are estimated instead of measured.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, out)

      
      Update the states, `out` given by `compute_output`.
















      ..
          !! processed by numpydoc !!


.. py:class:: ObserverBasedVHzController(par, reference_gen, alpha_tau = 2 * pi * 20, alpha_psi = 2 * pi * 100, alpha_f = 2 * pi * 1, alpha_o = 2 * pi * 200, k_o = None, T_s = 0.00025)

   
   Observer-based V/Hz controller for synchronous machine drives.

   This class implements sensorless observer-based V/Hz control. Rotor coordinates and
   decoupling between the stator flux and torque channels are used [#Tii2025a]_.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param reference_gen: Flux and torque reference generator, e.g., :class:`ReferenceGenerator`.
   :type reference_gen: BaseFluxReferenceGenerator
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*20.
   :type alpha_tau: float, optional
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_psi: float, optional
   :param alpha_f: Bandwidth of the low-pass filter of the torque estimate (rad/s), defaults to
                   2*pi*1.
   :type alpha_f: float, optional
   :param alpha_o: Angle estimation pole (rad/s), defaults to 2*pi*200.
   :type alpha_o: float, optional
   :param k_o: Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s),
               defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` (incremental
               inductances at zero current).
   :type k_o: Callable[[float], float], optional
   :param T_s: Sampling period (s), defaults to 250e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas, w_M_ref)

      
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


.. py:class:: ObserverOutputs

   
   Feedback signals for the control system in estimated rotor coordinates.
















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

   In DPWM [#Hav1998]_, each leg is clamped to a DC rail for 120° of the fundamental
   period in the linear modulation range, which reduces the average switching frequency
   to about 2/3 of the carrier frequency. The voltage is the same as in space-vector
   PWM.

   The realized voltage is corrected for the duty-ratio error `d_err` using the
   measured currents. In DPWM, the error of the clamped leg is compensated for by
   shifting the other legs.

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
                  1.5 (the middle of the sampling period in which the duty ratios are applied).
   :type k_pred: float, optional
   :param d_min: Minimum duty ratio of a switching leg, e.g., due to the gate drivers
                 [#Wel2006]_, in the range [0, 0.5), defaults to 0 (no limit). A duty ratio in
                 the range `(0, d_min)` is rounded to 0 or `d_min`, and in the range
                 `(1 - d_min, 1)` to `1 - d_min` or 1, whichever gives the realized duty ratio
                 nearer to that of the voltage reference.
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
      sampling periods and the measured DC-bus voltage. The measured currents are also
      stored for the feedforward compensation.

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


.. py:class:: ReferenceGenerator(par, i_s_max, psi_s_min = None, psi_s_max = inf, k_u = 0.9, k_mtpv = 0.9, alpha_ref = 2 * pi * 100)

   Bases: :py:obj:`ReferenceGeneratorBase`


   
   Optimal feedforward reference generator for synchronous machines.

   This class computes the optimal flux, limited torque, and current references from a
   given torque reference. The MTPA locus as well as the current, voltage, and MTPV
   limits are taken into account. This class can be used also for a saturated machine
   model. The flux and torque references are computed using precomputed lookup tables
   [#Mey2006]_, [#Awa2018]_. The current reference is generated dynamically using a
   tracking law [#Sar2026]_.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param psi_s_min: Minimum stator flux (Vs), defaults to `par.psi_f`. It must be given for machines
                     without PMs.
   :type psi_s_min: float, optional
   :param psi_s_max: Maximum stator flux (Vs), defaults to `inf`.
   :type psi_s_max: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_mtpv: MTPV margin, defaults to 0.9.
   :type k_mtpv: float, optional
   :param alpha_ref: Bandwidth of the current-reference tracking (rad/s) in current-vector control,
                     defaults to 2*pi*100. It should be well below the sampling frequency to maintain
                     a numerical margin.
   :type alpha_ref: float, optional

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

.. py:class:: ReferenceGeneratorBase(par, i_s_max, psi_s_min, psi_s_max, k_u, k_mtpv, alpha_ref)

   
   Base class for the optimal reference generators of synchronous machines.

   The subclasses give the MTPA flux in `_get_mtpa_flux` and the maximum torque of the
   current and MTPV limits in `_get_max_torque`. The current reference, needed only for
   current-vector control, is a state driven toward the flux and torque references by a
   tracking law [#Sar2026]_. The parameters are described in `ReferenceGenerator`.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(tau_M_ref, fbk)

      
      Compute the current reference.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals, of which `w_m`, `u_dc`, and `caught` are used.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the current reference `i_s` in rotor coordinates in
                addition to the flux and torque references.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_flux_and_torque_refs(tau_M_ref, fbk)

      
      Compute the flux and torque references.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals, of which `w_m` and `u_dc` are used.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the stator flux magnitude reference `psi_s` and the
                limited torque reference `tau_M`.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the current-reference state.
















      ..
          !! processed by numpydoc !!


.. py:class:: ReferenceGeneratorOnline(par, i_s_max, psi_s_min = None, psi_s_max = inf, k_u = 0.9, k_mtpv = 0.9, alpha_ref = 2 * pi * 100)

   Bases: :py:obj:`ReferenceGeneratorBase`


   
   Optimal feedforward online reference generator for synchronous machines.

   This class computes the same references as `ReferenceGenerator`, but it tracks the
   MTPA, MTPV, and current-limit operating points online by tracking laws [#Sar2026]_
   instead of using precomputed lookup tables.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param psi_s_min: Minimum stator flux (Vs), defaults to `par.psi_f`. It must be given for machines
                     without PMs.
   :type psi_s_min: float, optional
   :param psi_s_max: Maximum stator flux (Vs), defaults to `inf`.
   :type psi_s_max: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_mtpv: MTPV margin, defaults to 0.9.
   :type k_mtpv: float, optional
   :param alpha_ref: Bandwidth of the reference tracking (rad/s), defaults to 2*pi*100.
   :type alpha_ref: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: update(ref, fbk)

      
      Update the tracking states.
















      ..
          !! processed by numpydoc !!


.. py:class:: References

   
   Reference signals of the drive controllers, NaN if not used.
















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

   The maps should be lossless, i.e., the current should be the gradient of the field
   energy multiplied by 2/3 with respect to the real and imaginary parts of the flux
   linkage, see :doc:`/model/drive/synchronous_machine`. This is not checked. The maps
   in `motulator.drive.gradnet` are lossless.

   The PM-flux linkage `psi_f` is computed from the map as the d-axis flux linkage at
   zero current. A negligible value is set to zero, and the machine is then treated as
   one without permanent magnets.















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

      
      Current (A) as a function of the flux linkage (Vs), given by the current map if
      available, otherwise solved iteratively from the flux map.
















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


.. py:class:: SignalInjectionObserver(par, U_inj = 250, N_inj = 1, alpha_o = None, J = None, T_s = 0.000125)

   
   Speed and angle observer with signal injection.

   This class implements a square-wave signal injection for low-speed operation
   [#Yoo2011]_, with the demodulation according to [#Kim2012]_. Cross-saturation errors
   are compensated for using flux maps [#Cap2001]_. A related adjustable-frequency
   method is presented in [#Yu2022]_. The speed is estimated by a phase-locked loop or,
   if the inertia `J` is given, by the speed observer based on the mechanical model
   [#Kim2003]_. While the voltage is unknown, no voltage is injected, and the angle
   estimate follows the speed estimate.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param U_inj: Injected voltage amplitude (V), defaults to 250.
   :type U_inj: float, optional
   :param N_inj: Number of sampling periods per injection voltage half-period, defaults to 1. The
                 injection frequency is ``1/(2*N_inj*T_s)``. Reducing this frequency requires
                 reducing `alpha_o` accordingly.
   :type N_inj: int, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*50, divided by sqrt(3) if `J`
                   is given.
   :type alpha_o: float | None, optional
   :param J: Inertia of the mechanical system (kgm²). Defaults to None, which means the
             mechanical system model is not used.
   :type J: float | None, optional
   :param T_s: Sampling period (s) of the controller, used in the gain selection, defaults to
               125e-6.
   :type T_s: float, optional

   .. rubric:: References

   .. [#Yoo2011] Yoon, Sul, Morimoto, Ide, "High-bandwidth sensorless algorithm for AC
      machines based on square-wave-type voltage injection," IEEE Trans. Ind. Appl.,
      2011, https://doi.org/10.1109/TIA.2011.2126552

   .. [#Kim2012] Kim, Ha, Sul, "PWM switching frequency signal injection sensorless
      method in IPMSM," IEEE Trans. Ind. Appl., 2012,
      https://doi.org/10.1109/TIA.2012.2210175

   .. [#Cap2001] Capecchi, Guglielmi, Pastorelli, Vagati, "Position-sensorless control
      of the transverse-laminated synchronous reluctance motor," IEEE Trans. Ind.
      Appl., 2001, https://doi.org/10.1109/28.968190

   .. [#Yu2022] Yu, Wang, "Position sensorless control of IPMSM using adjustable
      frequency setting square-wave voltage injection," IEEE Trans. Power Electron.,
      2022, https://doi.org/10.1109/TPEL.2022.3179611

   .. [#Kim2003] Kim, Harke, Lorenz, "Sensorless control of interior permanent-magnet
      machine drives with zero-phase lag position estimation," IEEE Trans. Ind. Appl.,
      2003, https://doi.org/10.1109/TIA.2003.818966















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_c_ab, meas)

      
      Compute the feedback signals for the control system.

      :param u_c_ab: Converter voltage (V) in stationary coordinates, or None if unknown.
      :type u_c_ab: complex | None
      :param meas: Measured signals.
      :type meas: Measurements

      :returns: **out** -- Feedback signals for the control system.
      :rtype: ObserverOutputs















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, out)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


   .. py:property:: w_M
      :type: float


      
      Mechanical angular rotor speed estimate (rad/s), also an initial value.
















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

.. py:class:: SpeedFluxObserver(par, sensorless = True, alpha_o = None, k_o = None, k_f = None, c_q = 1.0, J = None, T_s = 0.000125)

   
   Flux observer with speed estimation.

   This observer estimates the stator flux linkage, the rotor angle, and the rotor
   speed. The flux linkage and the rotor angle are estimated as in
   :class:`FluxObserver`, and the rotor speed by :class:`SpeedObserver`.

   :param par: Machine model parameters.
   :type par: BaseSynchronousMachineControlPars
   :param sensorless: If False, the measured rotor angle is used, defaults to True.
   :type sensorless: bool, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*50 if `sensorless` is True,
                   otherwise 2*pi*400, divided by sqrt(3) if `J` is given.
   :type alpha_o: float | None, optional
   :param k_o: Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s).
               If None, defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` if
               `sensorless` is True (incremental inductances at zero current), otherwise
               ``lambda w_m: 2*pi*15``.
   :type k_o: Callable[[float], float] | None, optional
   :param k_f: PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
               If None, the gain is zero, i.e., the PM-flux linkage is not estimated.
   :type k_f: Callable[[float], float] | None, optional
   :param c_q: Scaling factor of the q-axis flux linkage of the model in the position error
               signal of sensorless operation, defaults to 1, see :class:`FluxObserver`.
   :type c_q: float, optional
   :param J: Inertia of the mechanical system (kgm²). Defaults to None, which means the
             mechanical system model is not used.
   :type J: float | None, optional
   :param T_s: Sampling period (s) of the controller, used in the gain selection, defaults to
               125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: catch(delta_i_s_ab, i_s_ab, T_s)

      
      Initialize the estimates from the current response to a zero-voltage period.

      The back-EMF drives the current along the negative q axis of the rotor, which
      gives the rotor angle and the speed magnitude (a flying start, cf. [#Tan2009]_),
      the direction of rotation being taken from the speed estimate. The resistive
      voltage drop and the cross-coupling of the current are neglected.

      It is called by `compute_output` at the end of the first zero-voltage period
      after the release of the gates, see `VectorControlSystem`.

      :param delta_i_s_ab: Change of the stator current (A) over the period, in stator coordinates.
      :type delta_i_s_ab: complex
      :param i_s_ab: Stator current (A) at the end of the period, in stator coordinates.
      :type i_s_ab: complex
      :param T_s: Length of the period (s).
      :type T_s: float

      :returns: True if the estimates were initialized, False if the back-EMF is too small
                (e.g., at standstill) or the machine has no magnets.
      :rtype: bool

      .. rubric:: References

      .. [#Tan2009] Taniguchi, Mochiduki, Yamakawa, Wakao, Kondo, Yoneyama, "Starting
         procedure of rotational sensorless PMSM in the rotating condition," IEEE
         Trans. Ind. Appl., 2009, https://doi.org/10.1109/TIA.2008.2009496















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_output(u_c_ab, meas)

      
      Compute the feedback signals for the control system.

      :param u_c_ab: Converter voltage (V) in stationary coordinates, or None if unknown, see
                     :class:`FluxObserver`. When the voltage is known again, the estimates of a
                     sensorless observer are initialized with a flying start, see `catch`.
      :type u_c_ab: complex | None
      :param meas: Measured signals, including the rotor angle if `sensorless` is False.
      :type meas: Measurements

      :returns: **out** -- Feedback signals for the control system.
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


   
   Interface of the V/Hz controllers.

   The attribute `T_s` is the sampling period (s), which the rate limiter of the speed
   reference uses.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute the references from the feedback signals.

      The references include the sampling period `T_s` and the stator voltage
      reference `u_s` in the controller coordinates.















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas, w_M_ref)

      
      Get feedback signals, `u_c_ab` None if unknown.
















      ..
          !! processed by numpydoc !!


.. py:class:: VectorControlSystem(inner_ctrl, speed_ctrl = None, pwm = None)

   Bases: :py:obj:`DriveControlSystem`\ [\ :py:obj:`VectorController`\ ]


   
   Vector control system.

   The inner controller (e.g., current-vector or flux-vector control) gets the torque
   reference, either directly or from the speed controller.

   In standby, the inner controller computes its output for zero torque, and the speed
   controller is not updated. After the release of the gates, the first two sampling
   periods of a sensorless drive are zero-voltage periods, and the observer can catch a
   rotating machine from the current response to the first one (flying start).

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


   
   Interface of the vector controllers.
















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute the references from the torque reference (Nm) and the feedback signals.

      The references include the sampling period `T_s`, the stator voltage reference
      `u_s` in the controller coordinates, and the limited torque reference `tau_M`,
      which the speed controller needs for its anti-windup.















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas)

      
      Get feedback signals, `u_c_ab` None if unknown.
















      ..
          !! processed by numpydoc !!


   .. py:property:: sensorless
      :type: bool


      
      True if the rotor speed and angle are estimated instead of measured.
















      ..
          !! processed by numpydoc !!


