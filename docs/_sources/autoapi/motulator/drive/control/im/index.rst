motulator.drive.control.im
==========================

.. py:module:: motulator.drive.control.im

.. autoapi-nested-parse::

   Controls for induction machine drives.

   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.drive.control.im.BaseCurrentReferenceGenerator
   motulator.drive.control.im.BaseFluxReferenceGenerator
   motulator.drive.control.im.BaseInductionMachineControlPars
   motulator.drive.control.im.ControlLaw
   motulator.drive.control.im.CurrentController
   motulator.drive.control.im.CurrentReferenceGenerator
   motulator.drive.control.im.CurrentVectorController
   motulator.drive.control.im.DiscreteCurrentController
   motulator.drive.control.im.DriveControlSystem
   motulator.drive.control.im.Feedbacks
   motulator.drive.control.im.FluxObserver
   motulator.drive.control.im.FluxReferenceGenerator
   motulator.drive.control.im.FluxTorqueController
   motulator.drive.control.im.FluxTorqueControllerBase
   motulator.drive.control.im.FluxTorqueFeedbacks
   motulator.drive.control.im.FluxVectorController
   motulator.drive.control.im.InductionMachineInvGammaPars
   motulator.drive.control.im.InductionMachinePars
   motulator.drive.control.im.InverterNonlinearity
   motulator.drive.control.im.Measurements
   motulator.drive.control.im.Observer
   motulator.drive.control.im.ObserverBasedVHzController
   motulator.drive.control.im.ObserverOutputs
   motulator.drive.control.im.OpenLoopVHzController
   motulator.drive.control.im.OpenLoopVHzFeedbacks
   motulator.drive.control.im.PIController
   motulator.drive.control.im.PWM
   motulator.drive.control.im.References
   motulator.drive.control.im.SpeedController
   motulator.drive.control.im.SpeedFluxObserver
   motulator.drive.control.im.SpeedObserver
   motulator.drive.control.im.StatorResistanceAdaptation
   motulator.drive.control.im.VHzControlSystem
   motulator.drive.control.im.VHzController
   motulator.drive.control.im.VectorControlSystem
   motulator.drive.control.im.VectorController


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


.. py:class:: BaseInductionMachineControlPars

   Bases: :py:obj:`Protocol`


   
   Base class for induction machine parameters, as used by the control systems.

   The control systems use the Γ model with a constant leakage inductance, see
   `InductionMachinePars`.















   ..
       !! processed by numpydoc !!

   .. py:method:: gamma_pars()

      
      Γ-model parameters.

      :returns: Γ-model parameters, which the control systems use.
      :rtype: InductionMachinePars















      ..
          !! processed by numpydoc !!


.. py:class:: ControlLaw

   Bases: :py:obj:`Protocol`


   
   Interface of the control laws of the vector controllers.

   The control laws are, e.g., current controllers and flux and torque controllers.
   They get the reference signals `ref` from the reference generator and the feedback
   signals `fbk` from the observer. The sampling period is `ref.T_s`. The realized
   voltage, e.g., for the anti-windup, is `fbk.u_s` in drives and `fbk.u_c` in grid
   converters, set by the control system. At every sampling instant, `compute_output`
   is called before the modulation and `update` after it. A control law may have
   states, so every controller needs its own. A control law designed for a sampling
   period has it as the attribute `T_s`, which must equal that of the controller.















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

   
   2DOF PI current controller for induction machines.

   The currents are mapped at the rotor flux estimate to the stator flux linkages
   relative to that at zero current, which are controlled. The magnetic saturation is
   thus taken into account as in [#Awa2019a]_, see :doc:`/control/drive/current_ctrl`.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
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


.. py:class:: CurrentReferenceGenerator(par, psi_s_nom, i_s_max, w_s_nom = 2 * pi * 50, k_u = 0.95, k_fw = None)

   
   Current reference generator for induction machines.

   The d component `i_sd_ref` of the current reference sets the magnetization and the
   q component `i_sq_ref` the torque. The components are in the coordinates of the
   inverse-Γ rotor flux linkage ``psi_R = psi_s - L_sgm*i_s`` at the operating point,
   where the torque is ``3/2*n_p*abs(psi_R)*i_sq`` with the q component `i_sq` of the
   stator current. In the base-speed region, `i_sd_ref` is the stator current at no
   load at the nominal stator flux. In field weakening::

       i_sd_ref = (k_fw/s)*(u_s_max - abs(u_s_ref))

   where `1/s` refers to integration, ``u_s_max = k_u*u_dc/sqrt(3)`` is the maximum
   stator voltage in the linear modulation region, `u_s_ref` is the (unlimited) stator
   voltage reference, and `k_fw` is the field-weakening gain. The field-weakening
   method and its tuning correspond roughly to [#Hin2006]_. The q component is limited
   by the maximum stator current and the breakdown torque.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param psi_s_nom: Nominal stator flux linkage (Vs).
   :type psi_s_nom: float
   :param i_s_max: Maximum stator current (A), at least the magnetizing current at `psi_s_nom`.
   :type i_s_max: float
   :param w_s_nom: Nominal stator angular frequency (rad/s), defaults to 2*pi*50.
   :type w_s_nom: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.95.
   :type k_u: float, optional
   :param k_fw: Field-weakening gain (1/H), defaults to ``2*R_R/(w_s_nom*L_sgm**2)`` with the
                inverse-Γ model parameters at the operating point.
   :type k_fw: float, optional

   .. rubric:: References

   .. [#Hin2006] Hinkkanen, Luomi, "Braking scheme for vector-controlled induction
      motor drives equipped with diode rectifier without braking resistor," IEEE Trans.
      Ind. Appl., 2006, https://doi.org/10.1109/TIA.2006.880852















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(tau_M_ref, fbk)

      
      Compute the current reference.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the stator current reference `i_s` in the controller
                coordinates and the limited torque reference `tau_M`.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the field weakening based on the unlimited voltage reference.
















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentVectorController(par, reference_gen, current_ctrl = None, observer = None, T_s = 0.000125)

   
   Current-vector controller for induction machine drives.

   :param par: Machine model parameters for the default parts.
   :type par: BaseInductionMachineControlPars
   :param reference_gen: Current reference generator, e.g., :class:`CurrentReferenceGenerator`.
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


   .. py:method:: get_feedback(u_s_ab, meas)

      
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

   
   Direct discrete-time current controller for induction machines.

   The flux linkages are controlled as in :class:`CurrentController`, but the
   controller is designed directly in discrete time [#Awa2019a]_, which allows a higher
   bandwidth compared with the sampling frequency.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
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

   The measured converter current and the realized converter voltage are used as the
   stator current and voltage.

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

.. py:class:: FluxObserver(par, k_o, R_s_adaptation = None)

   
   Reduced-order flux observer.

   The observer structure is similar to [#Hin2010]_. It is implemented in discrete time
   with hold-equivalent predictions, cf. [#Bot1993]_, [#Hin2018]_. The weight `h`
   selects between the model-based rotor speed error signal (`h = 0`, sensorless) and
   an external one (`h = 1`, e.g., from the speed measurement). In sensorless
   operation, the stator resistance estimate can be adapted.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param k_o: Observer gain as a function of the electrical rotor angular speed (rad/s) and
               the inverse rotor time constant (1/s) at the operating point.
   :type k_o: Callable[[float, float], complex]
   :param R_s_adaptation: Stator resistance adaptation, defaults to None, i.e., the stator resistance
                          estimate is `par.R_s`.
   :type R_s_adaptation: StatorResistanceAdaptation | None, optional

   .. rubric:: References

   .. [#Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
      stator-resistance adaptation for speed-sensorless induction motor drives," IEEE
      Trans. Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650

   .. [#Bot1993] Bottura, Silvino, de Resende, "A flux observer for induction machines
      based on a time-variant discrete model," IEEE Trans. Ind. Appl., 1993,
      https://doi.org/10.1109/28.216543

   .. [#Hin2018] Hinkkanen, Saarakkala, Awan, Mölsä, Tuovinen, "Observers for
      sensorless synchronous motor drives: Framework for design and analysis," IEEE
      Trans. Ind. Appl., 2018, https://doi.org/10.1109/TIA.2018.2858753















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_s_ab, meas, w_M, eps_ext = 0.0, h = 0.0)

      
      Compute the feedback signals for the control system.

      :param u_s_ab: Stator voltage (V) in stator coordinates, averaged over the ongoing sampling
                     period, i.e., from this sampling instant to the next one. If None (unknown
                     voltage, e.g., with blocked gates), the flux estimate follows the current
                     model alone, also at the next sampling instant.
      :type u_s_ab: complex | None
      :param meas: Measured signals, of which `i_s_ab` and `u_dc` are used.
      :type meas: Measurements
      :param w_M: Rotor speed (mechanical rad/s), typically from the speed observer.
      :type w_M: float
      :param eps_ext: External rotor speed error signal (mechanical rad/s), defaults to 0.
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


.. py:class:: FluxReferenceGenerator(par, psi_s_nom, i_s_max, tau_M_max = inf, k_u = 0.9, k_b = 0.9)

   
   Flux and torque reference generator for induction machines.

   This class is used in flux-vector control and observer-based V/Hz control. The
   current and breakdown torque limits are computed with the inverse-Γ model parameters
   at the operating point, see :doc:`/control/drive/reference_gen`.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param psi_s_nom: Nominal stator flux linkage (Vs).
   :type psi_s_nom: float
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param tau_M_max: Maximum torque reference (Nm), defaults to `inf`.
   :type tau_M_max: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_b: Breakdown torque margin, defaults to 0.9.
   :type k_b: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_flux_and_torque_refs(tau_M_ref, fbk)

      
      Compute the flux and torque references.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the stator flux magnitude reference `psi_s` and the
                limited torque reference `tau_M`.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      No states to update.
















      ..
          !! processed by numpydoc !!


.. py:class:: FluxTorqueController(par, alpha_tau = 2 * pi * 100, alpha_psi = None, alpha_i = None)

   Bases: :py:obj:`motulator.drive.control._common.FluxTorqueControllerBase`


   
   Flux and torque controller for induction machines.

   The control directions are given by the auxiliary current ``psi_r/L_ell`` of the Γ
   model.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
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

   
   Flux-vector controller for induction machine drives.

   This class implements a variant of flux-vector control. Decoupling between the
   stator flux and torque channels is used [#Tii2025b]_.

   :param par: Machine model parameters for the default parts.
   :type par: BaseInductionMachineControlPars
   :param reference_gen: Flux and torque reference generator, e.g., :class:`FluxReferenceGenerator`.
   :type reference_gen: BaseFluxReferenceGenerator
   :param flux_torque_ctrl: Flux and torque controller, defaults to :class:`FluxTorqueController`.
   :type flux_torque_ctrl: ControlLaw, optional
   :param observer: Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
   :type observer: Observer[ObserverOutputs], optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional

   .. rubric:: References

   .. [#Tii2025b] Tiitinen, Hinkkanen, Harnefors, "Sensorless flux-vector control
      framework: An extension for induction machines," IEEE Trans. Ind. Electron.,
      2025, https://doi.org/10.1109/TIE.2025.3559958















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, meas)

      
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


.. py:class:: InductionMachineInvGammaPars

   Bases: :py:obj:`BaseInductionMachinePars`, :py:obj:`BaseInductionMachineControlPars`


   
   Inverse-Γ model parameters of an induction machine.

   These constant parameters can be used both in control systems and in the machine
   model. The magnetic model is::

       psi_s = L_sgm*i_s + psi_R
       psi_R = L_M*(i_s + i_R)

   where the rotor flux linkage `psi_R` and the rotor current `i_R` are scaled such
   that the leakage inductance is on the stator side.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param R_s: Stator resistance (Ω).
   :type R_s: float
   :param R_R: Rotor resistance (Ω).
   :type R_R: float
   :param L_sgm: Leakage inductance (H).
   :type L_sgm: float
   :param L_M: Magnetizing inductance (H).
   :type L_M: float
   :param G_c: Core-loss conductance (S), connected between the stator resistance and the
               magnetic model, defaults to 0 (no core losses).
   :type G_c: float, optional

   .. attribute:: alpha

      Inverse rotor time constant (rad/s).

      :type: float















   ..
       !! processed by numpydoc !!

   .. py:property:: cage
      :type: CageImpedance


      
      Impedance of the rotor cage, i.e., the rotor resistance.
















      ..
          !! processed by numpydoc !!


   .. py:method:: gamma_pars()

      
      Γ-model parameters, which give the same machine model.
















      ..
          !! processed by numpydoc !!


   .. py:method:: magnetic_map(psi_s_dq, psi_r_dq, exp_j_theta_m)

      
      Magnetic map, the rotor quantities being `psi_R` and `i_R`.
















      ..
          !! processed by numpydoc !!


.. py:class:: InductionMachinePars

   Bases: :py:obj:`BaseInductionMachinePars`, :py:obj:`BaseInductionMachineControlPars`


   
   Γ-model parameters of an induction machine.

   These parameters can be used both in control systems and in the machine model. The
   magnetic model is [#Sle1989]_::

       psi_s = L_s*(i_s + i_r)
       psi_r = psi_s + L_ell*i_r

   The main-flux saturation is modeled by providing a callable `L_s` and the deep-bar
   effect by providing the cage impedance as `R_r`.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param R_s: Stator resistance (Ω).
   :type R_s: float
   :param R_r: Rotor resistance (Ω) or, for modeling the deep-bar effect, the cage impedance.
   :type R_r: float | CageImpedance
   :param L_ell: Leakage inductance (H).
   :type L_ell: float
   :param L_s: Stator inductance (H). If callable, it should be a function of the stator flux
               linkage magnitude (Vs), e.g., `StatorInductance`, and the magnetizing current
               ``psi/L_s(psi)`` should increase with the flux linkage magnitude `psi`.
   :type L_s: float | Callable[[float], float]
   :param G_c: Core-loss conductance (S), connected between the stator resistance and the
               magnetic model, defaults to 0 (no core losses).
   :type G_c: float, optional

   .. rubric:: References

   .. [#Sle1989] Slemon, "Modelling of induction machines for electric drives," IEEE
      Trans. Ind. Appl., 1989, https://doi.org/10.1109/28.44251















   ..
       !! processed by numpydoc !!

   .. py:property:: cage
      :type: CageImpedance


      
      Impedance of the rotor cage.
















      ..
          !! processed by numpydoc !!


   .. py:method:: gamma_pars()

      
      Γ-model parameters, i.e., these parameters.
















      ..
          !! processed by numpydoc !!


   .. py:method:: magnetic_map(psi_s_dq, psi_r_dq, exp_j_theta_m)

      
      Magnetic map.
















      ..
          !! processed by numpydoc !!


   .. py:method:: psi_r(i_s, psi_s)

      
      Rotor flux linkage as a function of the stator current and the stator flux.

      :param i_s: Stator current (A).
      :type i_s: complex
      :param psi_s: Stator flux linkage (Vs).
      :type psi_s: complex

      :returns: Rotor flux linkage (Vs), in the coordinates of the arguments.
      :rtype: complex















      ..
          !! processed by numpydoc !!


   .. py:method:: psi_s(i_s, psi_r)

      
      Stator flux linkage as a function of the stator current and the rotor flux.

      :param i_s: Stator current (A).
      :type i_s: complex
      :param psi_r: Rotor flux linkage (Vs).
      :type psi_r: complex

      :returns: Stator flux linkage (Vs), in the coordinates of the arguments.
      :rtype: complex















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

   .. py:method:: compute_output(u_s_ab, meas)

      
      Compute the feedback signals for the control system.

      :param u_s_ab: Stator voltage (V) in stator coordinates, averaged over the ongoing sampling
                     period, or None if unknown (e.g., with blocked gates).
      :type u_s_ab: complex | None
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


.. py:class:: ObserverBasedVHzController(par, reference_gen, alpha_tau = 2 * pi * 20, alpha_psi = 2 * pi * 100, alpha_f = 2 * pi * 1, k_o = None, T_s = 0.00025)

   
   Observer-based V/Hz controller for induction machine drives.

   This class implements sensorless observer-based V/Hz control. Decoupling between the
   stator flux and torque channels is used [#Tii2025b]_.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param reference_gen: Flux and torque reference generator, e.g., :class:`FluxReferenceGenerator`.
   :type reference_gen: BaseFluxReferenceGenerator
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*20.
   :type alpha_tau: float, optional
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_psi: float, optional
   :param alpha_f: Bandwidth of the low-pass filter of the torque estimate (rad/s), defaults to
                   2*pi*1.
   :type alpha_f: float, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed (rad/s) and
               the inverse rotor time constant (1/s) at the operating point, defaults to
               ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)``.
   :type k_o: Callable[[float, float], complex], optional
   :param T_s: Sampling period (s), defaults to 250e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, meas, w_M_ref)

      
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

   
   Feedback signals for the control system in synchronous coordinates.
















   ..
       !! processed by numpydoc !!

.. py:class:: OpenLoopVHzController(n_p, u_s_ref, T_s = 0.00025)

   
   Open-loop V/Hz controller for induction machine drives.

   The stator voltage reference, in coordinates rotating at the stator angular
   frequency ``w_s = n_p*w_M_ref``, is given by a V/Hz curve `u_s_ref` as a function of
   `w_s`, where `w_M_ref` is the rate-limited speed reference. The slip is not
   compensated for.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param u_s_ref: V/Hz curve, i.e., the stator voltage reference (V) as a function of the stator
                   angular frequency (rad/s).
   :type u_s_ref: Callable[[float], complex]
   :param T_s: Sampling period (s), defaults to 250e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, meas, w_M_ref)

      
      Get the feedback signals, `u_s_ab` None if unknown (blocked gates).
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Keep the time series in the controller coordinates.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the angle of the coordinate system.
















      ..
          !! processed by numpydoc !!


.. py:class:: OpenLoopVHzFeedbacks

   
   Feedback signals of the open-loop V/Hz controller.
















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


.. py:class:: References

   
   Reference signals of the drive controllers, NaN if not used.
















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

.. py:class:: SpeedFluxObserver(par, sensorless = True, alpha_o = None, k_o = None, J = None, R_s_adaptation = None, T_s = 0.000125)

   
   Flux observer with speed estimation.

   The rotor speed error signal is defined in :class:`FluxObserver`.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param sensorless: If False, the measured rotor speed is used, defaults to True.
   :type sensorless: bool, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*60 if `sensorless` is True,
                   otherwise 2*pi*400, halved if `J` is given.
   :type alpha_o: float | None, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed (rad/s) and
               the inverse rotor time constant (1/s) at the operating point. If None, defaults
               to ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)`` if
               `sensorless` is True, otherwise ``lambda w_m, alpha: 1 + 0.2*abs(w_m)/(alpha -
               1j*w_m)``.
   :type k_o: Callable[[float, float], complex] | None, optional
   :param J: Inertia of the mechanical system (kgm²). Defaults to None, which means the
             mechanical system model is not used.
   :type J: float | None, optional
   :param R_s_adaptation: Stator resistance adaptation in sensorless operation. Defaults to None, i.e.,
                          the stator resistance estimate is `par.R_s`.
   :type R_s_adaptation: StatorResistanceAdaptation | None, optional
   :param T_s: Sampling period (s) of the controller, used in the gain selection, defaults to
               125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_s_ab, meas)

      
      Compute the feedback signals for the control system.

      :param u_s_ab: Stator voltage (V) in stator coordinates, or None if unknown, see
                     :class:`FluxObserver`.
      :type u_s_ab: complex | None
      :param meas: Measured signals, including the rotor speed if `sensorless` is False.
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


   .. py:method:: update(T_s, eps, tau_M)

      
      Update mechanical state estimates.

      :param T_s: Sampling period (s).
      :type T_s: float
      :param eps: Estimation error signal: mechanical speed (rad/s) or mechanical position
                  (rad) for induction machines or synchronous machines, respectively.
      :type eps: float
      :param tau_M: Electromagnetic torque estimate (Nm), used if `J` is given.
      :type tau_M: float















      ..
          !! processed by numpydoc !!


.. py:class:: StatorResistanceAdaptation

   
   Stator resistance adaptation of the flux observer.

   The stator resistance estimate is adapted with the component of the estimation
   error along the rotor flux estimate [#Hin2010]_. The adaptation rate fades out near
   no load and toward the stator angular frequency `w_D`, and it is limited to the
   fraction `r` of the stability limit.

   :param psi_r_min: Rotor flux magnitude (Vs) below which the stator resistance estimate is held,
                     e.g., half of the nominal stator flux. The error signal is unreliable at a low
                     flux.
   :type psi_r_min: float
   :param k_R: Adaptation rate relative to the slip angular frequency, defaults to 0.25.
   :type k_R: float, optional
   :param w_D: Stator angular frequency (rad/s) above which the adaptation is off, defaults to
               2*pi*12.5.
   :type w_D: float, optional
   :param r: Fraction of the stability limit, 0 < r < 1, defaults to 0.2.
   :type r: float, optional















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


   .. py:method:: get_feedback(u_s_ab, meas, w_M_ref)

      
      Get feedback signals, `u_s_ab` None if unknown.
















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


   .. py:method:: get_feedback(u_s_ab, meas)

      
      Get feedback signals, `u_s_ab` None if unknown.
















      ..
          !! processed by numpydoc !!


   .. py:property:: sensorless
      :type: bool


      
      True if the rotor speed and angle are estimated instead of measured.
















      ..
          !! processed by numpydoc !!


