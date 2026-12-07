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

   motulator.drive.control.im.BaseInductionMachineControlPars
   motulator.drive.control.im.CurrentReferenceGenerator
   motulator.drive.control.im.CurrentVectorController
   motulator.drive.control.im.CurrentVectorControllerCfg
   motulator.drive.control.im.DriveControlSystem
   motulator.drive.control.im.Feedbacks
   motulator.drive.control.im.FluxObserver
   motulator.drive.control.im.FluxVectorController
   motulator.drive.control.im.FluxVectorControllerCfg
   motulator.drive.control.im.HybridMapLinearization
   motulator.drive.control.im.InductionMachineInvGammaPars
   motulator.drive.control.im.InductionMachinePars
   motulator.drive.control.im.InverterNonlinearity
   motulator.drive.control.im.Measurements
   motulator.drive.control.im.ObserverBasedVHzController
   motulator.drive.control.im.ObserverBasedVHzControllerCfg
   motulator.drive.control.im.ObserverOutputs
   motulator.drive.control.im.OpenLoopVHzController
   motulator.drive.control.im.OpenLoopVHzFeedbacks
   motulator.drive.control.im.PIController
   motulator.drive.control.im.PWM
   motulator.drive.control.im.ReferenceGenerator
   motulator.drive.control.im.References
   motulator.drive.control.im.SaturatedInductionMachinePars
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

.. py:class:: BaseInductionMachineControlPars

   Bases: :py:obj:`Protocol`


   
   Base class for induction machine parameters, as used by the control systems.

   The control systems use the stator resistance, the rotor cage, and the hybrid map of
   the magnetic model, which gives the stator flux linkage and the rotor current as
   functions of the stator current and the rotor flux linkage. The hybrid map plays the
   role of the flux map of a synchronous machine: it is evaluated at the measured
   stator current and at the rotor flux linkage, which changes slowly. The rotor
   quantities can be scaled freely, as in `BaseInductionMachinePars`.















   ..
       !! processed by numpydoc !!

   .. py:property:: cage
      :type: CageImpedance


      
      Impedance of the rotor cage.
















      ..
          !! processed by numpydoc !!


   .. py:method:: hybrid_map(i_s, psi_r)

      
      Hybrid map as a function of the stator current and the rotor flux linkage.

      :param i_s: Stator current (A).
      :type i_s: complex
      :param psi_r: Rotor flux linkage (Vs).
      :type psi_r: complex

      :returns: Stator flux linkage (Vs) and rotor current (A), in the coordinates of the
                arguments.
      :rtype: tuple[complex, complex]















      ..
          !! processed by numpydoc !!


   .. py:method:: linearize_hybrid_map(i_s, psi_r)

      
      Hybrid map and its partial derivatives.

      :param i_s: Stator current (A).
      :type i_s: complex
      :param psi_r: Rotor flux linkage (Vs).
      :type psi_r: complex

      :returns: Hybrid map and its partial derivatives, in the coordinates of the arguments.
      :rtype: HybridMapLinearization















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentReferenceGenerator(par, psi_s_nom, i_s_max, w_s_nom, k_u, k_fw)

   
   Current reference generator.

   The d component `i_sd_ref` of the current reference sets the magnetization and the
   q component `i_sq_ref` the torque. The components are in the coordinates of the
   inverse-Γ rotor flux linkage ``psi_R = psi_s - L_sgm*i_s`` at the operating point,
   and the reference is returned in the coordinates of the feedback signals::

       i_s_ref = (i_sd_ref + 1j*i_sq_ref)*psi_R/abs(psi_R)

   If the component of `psi_R` along the rotor flux estimate `psi_r` is not positive,
   the reference is in the coordinates of `psi_r` and `i_sq_ref` is zero. This is the
   case at the start of the magnetization of a machine with deep rotor bars, whose
   `L_sgm` includes the inductance of the cage at low frequencies. At ``psi_r = 0``,
   the reference is not rotated. In the coordinates of `psi_R`, the torque is
   ``1.5*n_p*abs(psi_R)*i_sq``, where `i_sq` is the q component of the stator current,
   also with magnetic saturation. In the base-speed region, `i_sd_ref` is the stator
   current at no load at the nominal stator flux, solved from the hybrid map. In field
   weakening::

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
   :param w_s_nom: Nominal stator angular frequency (rad/s).
   :type w_s_nom: float
   :param k_u: Voltage utilization factor.
   :type k_u: float
   :param k_fw: Field-weakening gain (1/H). If None, ``2*R_R/(w_s_nom*L_sgm**2)`` is used, with
                the inverse-Γ model parameters at the operating point.
   :type k_fw: float | None

   .. rubric:: References

   .. [#Hin2006] Hinkkanen, Luomi, "Braking scheme for vector-controlled induction
      motor drives equipped with diode rectifier without braking resistor," IEEE Trans.
      Ind. Appl., 2006, https://doi.org/10.1109/TIA.2006.880852















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk, op_par)

      
      Compute the stator current reference.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals.
      :type fbk: ObserverOutputs
      :param op_par: Inverse-Γ model parameters at the operating point.
      :type op_par: InductionMachineInvGammaPars

      :returns: Stator current reference (A) in the coordinates of the feedback signals and
                limited torque reference (Nm).
      :rtype: tuple[complex, float]















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, u_s_ref, u_dc)

      
      Field-weakening based on the unlimited reference voltage.

      :param T_s: Sampling period (s).
      :type T_s: float
      :param u_s_ref: Unlimited stator voltage reference (V).
      :type u_s_ref: complex
      :param u_dc: DC-bus voltage (V).
      :type u_dc: float















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentVectorController(par, cfg)

   
   Current-vector controller for induction machine drives.

   The reference and measured currents are mapped by the hybrid map of the machine to
   the stator flux linkages at the rotor flux estimate, relative to the stator flux
   linkage at zero current, i.e., to the leakage flux linkages ``L_sgm*i_s`` of the
   inverse-Γ model. These flux linkages are controlled by the 2DOF PI controller or, if
   `discrete` is True, by the direct discrete-time controller. The magnetic saturation
   is thus taken into account as in the flux-linkage-based current control of
   synchronous machines [#Awa2019a]_.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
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

   :param psi_s_nom: Nominal stator flux linkage (Vs).
   :type psi_s_nom: float
   :param i_s_max: Maximum stator current (A), at least the magnetizing current at `psi_s_nom`.
   :type i_s_max: float
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*200.
   :type alpha_c: float, optional
   :param alpha_i: Current-control integral-action bandwidth (rad/s), defaults to `alpha_c`. Not
                   used if `discrete` is True.
   :type alpha_i: float | None, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*60 if `sensorless` is True,
                   otherwise 2*pi*400. If `J` is given, the default is halved, which keeps the
                   speed estimation gain approximately the same.
   :type alpha_o: float | None, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed and the
               inverse rotor time constant at the operating point. If None, defaults to
               ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)`` if
               `sensorless` is True, otherwise ``lambda w_m, alpha: 1 + 0.2*abs(w_m)/(alpha -
               1j*w_m)``.
   :type k_o: Callable[[float, float], complex] | None, optional
   :param w_s_nom: Nominal stator angular frequency (rad/s), defaults to 2*pi*50.
   :type w_s_nom: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.95.
   :type k_u: float, optional
   :param k_fw: Field-weakening gain (1/H), defaults to `2*R_R/(w_s_nom*L_sgm**2)`.
   :type k_fw: float | None, optional
   :param J: Inertia (kgm²). Defaults to None, meaning the mechanical system model is not
             used in speed estimation.
   :type J: float | None, optional
   :param R_s_adaptation: Stator resistance adaptation in sensorless control. Defaults to None, i.e., the
                          stator resistance estimate is `par.R_s`.
   :type R_s_adaptation: StatorResistanceAdaptation | None, optional
   :param sensorless: If True, sensorless control is used, defaults to True.
   :type sensorless: bool, optional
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

.. py:class:: FluxObserver(par, k_o, R_s_adaptation = None)

   
   Reduced-order flux observer.

   The observer structure is similar to [#Hin2010]_. The voltage model gives the stator
   flux linkage and the current model the rotor flux linkage, related by the hybrid map
   at the measured stator current. The estimation error is the difference between their
   rotor flux predictions. The estimates are corrected at the sampling instant, which
   gives the outputs, and predicted with a hold-equivalent discrete-time model, cf.
   [#Bot1993]_, [#Hin2018]_. The weight `h` selects between the model-based rotor
   speed error signal (`h = 0`, sensorless) and an external one (`h = 1`, e.g., from
   the speed measurement). In sensorless operation, the stator resistance estimate can
   be adapted.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param k_o: Observer gain as a function of the electrical angular speed of the rotor and the
               inverse rotor time constant at the operating point.
   :type k_o: Callable[[float, float], complex]
   :param R_s_adaptation: Stator resistance adaptation, defaults to None, i.e., the stator resistance
                          estimate is `par.R_s`.
   :type R_s_adaptation: StatorResistanceAdaptation | None, optional

   .. rubric:: Notes

   The pure voltage model corresponds to ``k_o = lambda w_m, alpha: 0``, resulting in
   the marginally stable estimation-error dynamics. The current model is obtained by
   setting ``k_o = lambda w_m, alpha: 1`` together with `h = 1`.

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

   .. py:method:: compute_output(u_s_ab, i_s_ab, w_M, eps_ext = 0.0, h = 0.0)

      
      Compute the feedback signals for the control system.

      :param u_s_ab: Stator voltage (V) in stator coordinates, averaged over the ongoing sampling
                     period, i.e., from this sampling instant to the next one. If None (unknown
                     voltage, e.g., with blocked gates), the flux estimate follows the current
                     model alone, also at the next sampling instant.
      :type u_s_ab: complex | None
      :param i_s_ab: Stator current (A) in stator coordinates.
      :type i_s_ab: complex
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


.. py:class:: FluxVectorController(par, cfg)

   
   Flux-vector controller for induction machine drives.

   This class implements a variant of flux-vector control. Decoupling between the
   stator flux and torque channels is used [#Tii2025b]_.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param cfg: Flux-vector controller configuration.
   :type cfg: FluxVectorControllerCfg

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

   :param psi_s_nom: Nominal stator flux linkage (Vs).
   :type psi_s_nom: float
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_tau: float, optional
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to `alpha_tau`.
   :type alpha_psi: float | None, optional
   :param alpha_i: Integral-action bandwidth (rad/s), defaults to `alpha_tau`.
   :type alpha_i: float | None, optional
   :param alpha_o: Speed estimation poles (rad/s). Defaults to 2*pi*60 if `sensorless` is True,
                   otherwise 2*pi*400. If `J` is given, the default is halved, which keeps the
                   speed estimation gain approximately the same.
   :type alpha_o: float | None, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed and the
               inverse rotor time constant at the operating point. If None, defaults to
               ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)`` if
               `sensorless` is True, otherwise ``lambda w_m, alpha: 1 + 0.2*abs(w_m)/(alpha -
               1j*w_m)``.
   :type k_o: Callable[[float, float], complex] | None, optional
   :param tau_M_max: Maximum torque reference (Nm), defaults to `inf`.
   :type tau_M_max: float, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_b: Breakdown torque margin, defaults to 0.9.
   :type k_b: float, optional
   :param J: Inertia (kgm²). Defaults to None, meaning the mechanical system model is not
             used in speed estimation.
   :type J: float | None, optional
   :param R_s_adaptation: Stator resistance adaptation in sensorless control. Defaults to None, i.e., the
                          stator resistance estimate is `par.R_s`.
   :type R_s_adaptation: StatorResistanceAdaptation | None, optional
   :param sensorless: If True, sensorless control is used, defaults to True.
   :type sensorless: bool, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: HybridMapLinearization

   Bases: :py:obj:`NamedTuple`


   
   Hybrid map and its partial derivatives at an operating point.

   The matrices act on the real and imaginary parts of the space vectors. For a
   lossless magnetic model, `L_t` and `G_r` are symmetric, and the partial derivative
   of the rotor current with respect to the stator current is ``-S.T``.

   :param psi_s: Stator flux linkage (Vs).
   :type psi_s: complex
   :param i_r: Rotor current (A).
   :type i_r: complex
   :param L_t: Incremental transient inductance matrix (H), i.e., the partial derivative of the
               stator flux linkage with respect to the stator current.
   :type L_t: ndarray, shape (2, 2)
   :param S: Partial derivative of the stator flux linkage with respect to the rotor flux
             linkage.
   :type S: ndarray, shape (2, 2)
   :param G_r: Partial derivative (1/H) of the rotor current with respect to the rotor flux
               linkage.
   :type G_r: ndarray, shape (2, 2)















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


   .. py:method:: hybrid_map(i_s, psi_r)

      
      Hybrid map, the rotor quantities being `psi_R` and `i_R`.
















      ..
          !! processed by numpydoc !!


   .. py:method:: linearize_hybrid_map(i_s, psi_r)

      
      Hybrid map and its partial derivatives, which are constant.
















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


   .. py:method:: hybrid_map(i_s, psi_r)

      
      Hybrid map.
















      ..
          !! processed by numpydoc !!


   .. py:method:: linearize_hybrid_map(i_s, psi_r)

      
      Hybrid map and its partial derivatives.
















      ..
          !! processed by numpydoc !!


   .. py:method:: magnetic_map(psi_s_dq, psi_r_dq, exp_j_theta_m)

      
      Magnetic map.
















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

   
   Observer-based V/Hz controller for induction machine drives.

   This class implements sensorless observer-based V/Hz control. Decoupling between the
   stator flux and torque channels is used [#Tii2025b]_.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param cfg: Observer-based V/Hz controller configuration.
   :type cfg: ObserverBasedVHzControllerCfg















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute references.
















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

   :param psi_s_nom: Nominal stator flux linkage (Vs).
   :type psi_s_nom: float
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param alpha_psi: Flux-control bandwidth (rad/s), defaults to 2*pi*100.
   :type alpha_psi: float, optional
   :param alpha_tau: Torque-control bandwidth (rad/s), defaults to 2*pi*20.
   :type alpha_tau: float, optional
   :param alpha_f: Bandwidth of the low-pass filter of the torque estimate (rad/s), defaults to
                   2*pi*1.
   :type alpha_f: float, optional
   :param k_o: Observer gain as a function of the electrical rotor angular speed and the
               inverse rotor time constant at the operating point. If None, defaults to
               ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)``.
   :type k_o: Callable[[float, float], complex] | None, optional
   :param k_u: Voltage utilization factor, defaults to 0.9.
   :type k_u: float, optional
   :param k_b: Breakdown torque margin, defaults to 0.9.
   :type k_b: float, optional
   :param T_s: Sampling period (s), defaults to 250e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: ObserverOutputs

   
   Feedback signals for the control system.
















   ..
       !! processed by numpydoc !!

.. py:class:: OpenLoopVHzController(n_p, u_s_ref, T_s = 0.00025)

   
   Open-loop V/Hz controller for induction machine drives.

   The stator voltage reference, in coordinates rotating at the stator angular
   frequency ``w_s = n_p*w_M_ref``, is given by a V/Hz curve `u_s_ref` as a function of
   `w_s`, where `w_M_ref` is the rate-limited speed reference. The slip is not
   compensated for. The linear curve ``1j*w_s*psi_s_nom`` gives the stator flux linkage
   `psi_s_nom` if the resistive voltage drop is negligible. With the stator inductance
   `L_s`, the curve ``(R_s/L_s + 1j*w_s)*psi_s_nom`` also includes the resistive
   voltage drop at no load.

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


   .. py:method:: compute_standby_output(fbk)

      
      Compute references while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_s_ab, i_s_ab, w_M_ref)

      
      Get feedback signals, `u_s_ab` None if unknown (blocked gates).
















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


.. py:class:: ReferenceGenerator(psi_s_nom, i_s_max, tau_M_max, k_u, k_b)

   
   Reference generator for flux-vector control and observer-based V/Hz control.

   The current and breakdown torque limits are computed with the inverse-Γ model
   parameters at the operating point. The rotor flux magnitude ``psi_R = abs(psi_s -
   L_sgm*i_s)`` is computed from the estimates with the same leakage inductance, which
   makes the current limit exact at the operating points on the limit, also with
   magnetic saturation.

   :param psi_s_nom: Nominal stator flux linkage (Vs).
   :type psi_s_nom: float
   :param i_s_max: Maximum stator current (A).
   :type i_s_max: float
   :param tau_M_max: Maximum torque reference (Nm).
   :type tau_M_max: float
   :param k_u: Voltage utilization factor.
   :type k_u: float
   :param k_b: Breakdown torque margin.
   :type k_b: float















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(tau_M_ref, fbk, op_par)

      
      Compute the stator flux and limited torque references.

      :param tau_M_ref: Torque reference (Nm).
      :type tau_M_ref: float
      :param fbk: Feedback signals.
      :type fbk: ObserverOutputs
      :param op_par: Inverse-Γ model parameters at the operating point.
      :type op_par: InductionMachineInvGammaPars

      :returns: Stator flux magnitude reference (Vs) and limited torque reference (Nm).
      :rtype: tuple[float, float]















      ..
          !! processed by numpydoc !!


.. py:class:: References

   
   Reference signals of the drive controllers.
















   ..
       !! processed by numpydoc !!

.. py:class:: SaturatedInductionMachinePars

   Bases: :py:obj:`BaseInductionMachinePars`, :py:obj:`BaseInductionMachineControlPars`


   
   Parameters of an induction machine with a general magnetic model.

   The magnetic model is specified as a current map (stator and rotor currents as
   functions of the stator and rotor flux linkages), which can include the saturation
   of the main flux and of the leakage flux as well as their mutual effects. The
   machine model uses the current map. The control systems use the hybrid map (see
   `BaseInductionMachineControlPars`), which the class solves from the current map
   iteratively at each evaluation. A class of its own that implements the hybrid map
   directly is faster.

   :param n_p: Number of pole pairs.
   :type n_p: int
   :param R_s: Stator resistance (Ω).
   :type R_s: float
   :param R_r: Rotor resistance (Ω) or, for modeling the deep-bar effect, the cage impedance.
   :type R_r: float | CageImpedance
   :param current_map_fcn: Stator current (A) and rotor current (A) as functions of the stator flux linkage
                           (Vs) and the rotor flux linkage (Vs). The quantities are complex space vectors
                           in any common coordinates, and both currents are positive into the windings. The
                           function should also accept arrays and be differentiable.
   :type current_map_fcn: Callable[[complex, complex], tuple[complex, complex]]
   :param G_c: Core-loss conductance (S), connected between the stator resistance and the
               magnetic model, defaults to 0 (no core losses).
   :type G_c: float, optional

   .. rubric:: Notes

   The magnetic model is lossless if the currents are the gradients of `W`, i.e., the
   stator current is ``dW/dpsi_sd + 1j*dW/dpsi_sq`` and the rotor current is
   ``dW/dpsi_rd + 1j*dW/dpsi_rq``, where `W` is the field energy multiplied by 2/3 and
   the flux linkages are ``psi_s = psi_sd + 1j*psi_sq`` and ``psi_r = psi_rd +
   1j*psi_rq``. Furthermore, `W` should depend only on the magnitudes of the flux
   linkages and on the angle between them, so that the map is the same in any
   coordinates. These conditions are not checked. As an example, the Γ model with
   constant inductances corresponds to::

       W = abs(psi_s)**2/(2*L_s) + abs(psi_r - psi_s)**2/(2*L_ell)

   .. rubric:: Examples

   The mutual saturation model in [#Tuo2010]_ fulfills the above conditions. Its
   per-unit parameters below are fitted to the experimental data of a 2.2-kW machine,
   with the exponents ``b = 1``, ``c = 1``, and ``d = 0``:

   >>> from motulator.drive.model import SaturatedInductionMachinePars
   >>> from motulator.drive.utils import BaseValues, NominalValues
   >>> base = BaseValues.from_nominal(NominalValues(U=400, I=5, f=50, P=2.2e3))
   >>> L_su, L_ellu, alpha, beta, gamma, a = 2.28, 0.216, 0.383, 0.511, 3.20, 7.5
   >>> def current_map(psi_s, psi_r):
   ...     psi_ell = psi_r - psi_s  # Leakage flux linkage
   ...     x, y = abs(psi_s) / base.psi, abs(psi_ell) / base.psi
   ...     k_m = 1 + alpha * x**a + gamma * L_su / 2 * x * y**2
   ...     k_r = 1 + beta * y + gamma * L_ellu / 3 * x**3
   ...     i_m = k_m * psi_s / (L_su * base.L)  # Magnetizing current
   ...     i_r = k_r * psi_ell / (L_ellu * base.L)
   ...     return i_m - i_r, i_r
   >>> par = SaturatedInductionMachinePars(
   ...     n_p=2,
   ...     R_s=0.0628 * base.Z,
   ...     R_r=0.0433 * base.Z,
   ...     current_map_fcn=current_map,
   ... )

   .. rubric:: References

   .. [#Tuo2010] Tuovinen, Hinkkanen, Luomi, "Modeling of saturation due to main and
      leakage flux interaction in induction machines," IEEE Trans. Ind. Appl., 2010,
      https://doi.org/10.1109/TIA.2010.2045210















   ..
       !! processed by numpydoc !!

   .. py:property:: cage
      :type: CageImpedance


      
      Impedance of the rotor cage.
















      ..
          !! processed by numpydoc !!


   .. py:method:: hybrid_map(i_s, psi_r)

      
      Hybrid map, solved from the current map.
















      ..
          !! processed by numpydoc !!


   .. py:method:: linearize_hybrid_map(i_s, psi_r)

      
      Hybrid map, solved from the current map, and its partial derivatives.
















      ..
          !! processed by numpydoc !!


   .. py:method:: magnetic_map(psi_s_dq, psi_r_dq, exp_j_theta_m)

      
      Magnetic map.
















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

.. py:class:: SpeedFluxObserver(par, alpha_o, T_s, k_o, J = None, R_s_adaptation = None)

   
   Flux observer with speed estimation.

   This class implements a reduced-order flux observer for induction machines with
   speed estimation. If the inertia of the mechanical system is provided, the observer
   also estimates the load torque, to avoid the lag in the speed estimate. The rotor
   speed error signal is defined in :class:`FluxObserver`.

   :param par: Machine model parameters.
   :type par: BaseInductionMachineControlPars
   :param alpha_o: Speed estimation pole (rad/s).
   :type alpha_o: float
   :param T_s: Sampling period (s). The poles of the ideal sensored estimation-error dynamics
               are placed at ``exp(-alpha_o*T_s)``.
   :type T_s: float
   :param k_o: Observer gain, see :class:`FluxObserver`.
   :type k_o: Callable[[float, float], complex]
   :param J: Inertia of the mechanical system (kgm²). Defaults to None, which means the
             mechanical system model is not used.
   :type J: float | None, optional
   :param R_s_adaptation: Stator resistance adaptation, see :class:`FluxObserver`.
   :type R_s_adaptation: StatorResistanceAdaptation | None, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_s_ab, i_s_ab, eps_ext = 0.0, h = 0.0)

      
      Compute feedback signals with speed estimation.

      :param u_s_ab: Stator voltage (V) in stator coordinates, or None if unknown, see
                     :class:`FluxObserver`.
      :type u_s_ab: complex | None
      :param i_s_ab: Stator current (A) in stator coordinates.
      :type i_s_ab: complex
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

      
      Update state observers.
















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


.. py:class:: StatorResistanceAdaptation

   
   Stator resistance adaptation of the flux observer.

   The stator resistance estimate is adapted with the component of the estimation
   error along the rotor flux estimate [#Hin2010]_::

       dR_s/dt = kappa*L_M*real(e_o/psi_r)

   where `L_M` is the magnetizing inductance of the inverse-Γ parameters at the
   operating point. For stability, the adaptation rate `kappa` is negative if
   ``w_s*w_r > 0`` (motoring and plugging) and positive otherwise (regenerating). Its
   magnitude is ``k_R*(1 - abs(w_s)/w_D)*abs(w_r)`` below the stator angular frequency
   `w_D` and zero above it, which fades the adaptation out near no load and at high
   speeds, and it is limited to `r` times the stability limit at the operating point
   [#Hin2010]_.

   :param k_R: Adaptation rate relative to the slip angular frequency, defaults to 0.25.
   :type k_R: float, optional
   :param w_D: Stator angular frequency (rad/s) above which the adaptation is off, defaults to
               2*pi*12.5.
   :type w_D: float, optional
   :param r: Stability margin factor, 0 < r < 1, defaults to 0.2.
   :type r: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: rate(alpha, w_m, w_s, G)

      
      Adaptation rate (1/s) at the operating point.

      :param alpha: Inverse rotor time constant (1/s).
      :type alpha: float
      :param w_m: Electrical angular speed of the rotor (rad/s).
      :type w_m: float
      :param w_s: Stator angular frequency (rad/s).
      :type w_s: float
      :param G: Observer gain acting on the error component along the rotor flux, i.e.,
                ``2*k_o1`` in sensorless operation of `FluxObserver`.
      :type G: complex

      :returns: Adaptation rate (1/s).
      :rtype: float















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


