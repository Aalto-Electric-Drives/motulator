motulator.grid.control
======================

.. py:module:: motulator.grid.control

.. autoapi-nested-parse::

   
   Controllers for grid converters.
















   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.grid.control.BaseCurrentReferenceGenerator
   motulator.grid.control.ControlLaw
   motulator.grid.control.CurrentController
   motulator.grid.control.CurrentLimiter
   motulator.grid.control.CurrentReferenceGenerator
   motulator.grid.control.CurrentVectorController
   motulator.grid.control.DCBusVoltageController
   motulator.grid.control.DisturbanceObserver
   motulator.grid.control.DisturbanceObserverOutputs
   motulator.grid.control.DualDisturbanceObserver
   motulator.grid.control.DualDisturbanceObserverOutputs
   motulator.grid.control.DualVoltageFormingReferenceGenerator
   motulator.grid.control.Feedbacks
   motulator.grid.control.GridController
   motulator.grid.control.GridConverterControlSystem
   motulator.grid.control.GridConverterPars
   motulator.grid.control.GridFollowingReferenceGenerator
   motulator.grid.control.GridFormingReferenceGenerator
   motulator.grid.control.GridFormingReferenceGeneratorBase
   motulator.grid.control.GridReferenceGenerator
   motulator.grid.control.InverterNonlinearity
   motulator.grid.control.Measurements
   motulator.grid.control.Observer
   motulator.grid.control.ObserverBasedGridController
   motulator.grid.control.ObserverOutputs
   motulator.grid.control.PLL
   motulator.grid.control.PWM
   motulator.grid.control.PowerSynchronizationController
   motulator.grid.control.PowerSynchronizationFeedbacks
   motulator.grid.control.References
   motulator.grid.control.SequenceObserverBasedGridController
   motulator.grid.control.SequenceObserverOutputs
   motulator.grid.control.SequenceReferences


Package Contents
----------------

.. py:class:: BaseCurrentReferenceGenerator

   Bases: :py:obj:`Protocol`


   
   Interface of the current reference generators.

   These generators are used in current-vector control. The method
   `compute_current_ref` is called before the control law and `update` after it. A
   generator may have states, so every controller needs its own.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(p_g_ref, q_g_ref, fbk)

      
      Compute the current reference.

      :param p_g_ref: Active-power reference (W).
      :type p_g_ref: float
      :param q_g_ref: Reactive-power reference (VAr).
      :type q_g_ref: float
      :param fbk: Feedback signals, given by the observer.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the converter current reference `i_c` in the
                controller coordinates and the limited power references `p_g` and `q_g`, of
                which the DC-bus voltage controller needs `p_g` for its anti-windup.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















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


.. py:class:: CurrentController(L, alpha_c = 2 * pi * 400, alpha_i = None)

   
   2DOF PI current controller for grid converters.

   The gains are selected such that the reference tracking has first-order dynamics
   with the bandwidth `alpha_c` if the inductance `L` is accurate. The PCC voltage is
   used as the feedforward signal.

   :param L: Inductance (H).
   :type L: float
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*400.
   :type alpha_c: float, optional
   :param alpha_i: Integral-action bandwidth (rad/s), defaults to `alpha_c`.
   :type alpha_i: float, optional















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


.. py:class:: CurrentLimiter(i_max)

   
   Limit the magnitude of the current, keeping its direction.

   :param i_max: Maximum current (A), peak value.
   :type i_max: float















   ..
       !! processed by numpydoc !!

.. py:class:: CurrentReferenceGenerator(i_max)

   
   Current reference generator for grid-following control.

   The current reference is computed from the power references and the PCC voltage, and
   its magnitude is limited.

   :param i_max: Maximum current (A), peak value.
   :type i_max: float















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(p_g_ref, q_g_ref, fbk)

      
      Compute the current reference.

      :param p_g_ref: Active-power reference (W).
      :type p_g_ref: float
      :param q_g_ref: Reactive-power reference (VAr).
      :type q_g_ref: float
      :param fbk: Feedback signals.
      :type fbk: ObserverOutputs

      :returns: Reference signals with the converter current reference `i_c` in the
                controller coordinates and the limited power references `p_g` and `q_g`.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      No states to update.
















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentVectorController(reference_gen, current_ctrl, observer = None, T_s = 0.000125)

   
   Current-vector grid-following controller.

   :param reference_gen: Current reference generator, e.g., :class:`CurrentReferenceGenerator`.
   :type reference_gen: BaseCurrentReferenceGenerator
   :param current_ctrl: Current controller, e.g., :class:`CurrentController`.
   :type current_ctrl: ControlLaw
   :param observer: Observer, defaults to `PLL()`.
   :type observer: Observer[ObserverOutputs], optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(p_g_ref, q_g_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute references for zero power while the gates are blocked.
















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

      
      Keep the time series in the controller coordinates.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: DCBusVoltageController(C_dc, alpha_dc, p_max = inf)

   Bases: :py:obj:`motulator.common.control._controllers.PIController`


   
   DC-bus voltage PI controller.

   This controller regulates the energy stored in the DC-bus capacitor (scaled square
   of the DC-bus voltage) in order to have a linear closed-loop system [#Hur2001]_.

   :param C_dc: DC-bus capacitance estimate (F).
   :type C_dc: float
   :param alpha_dc: Magnitude of the double closed-loop pole (rad/s). The reference-tracking
                    bandwidth is about `2.5*alpha_dc`.
   :type alpha_dc: float
   :param p_max: Limit for the maximum converter power (W), defaults to `inf`.
   :type p_max: float, optional

   .. rubric:: References

   .. [#Hur2001] Hur, Jung, Nam, "A fast dynamic DC-link power-balancing scheme for a
      PWM converter-inverter system," IEEE Trans. Ind. Electron., 2001,
      https://doi.org/10.1109/41.937412















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(y_ref, y, u_ff = 0.0)

      
      Compute the active-power reference.

      :param y_ref: DC-bus voltage reference (V).
      :type y_ref: float
      :param y: DC-bus voltage (V).
      :type y: float
      :param u_ff: Feedforward power (W), defaults to 0.
      :type u_ff: float, optional

      :returns: Active-power reference (W).
      :rtype: float















      ..
          !! processed by numpydoc !!


.. py:class:: DisturbanceObserver(par, alpha_o = 2 * pi * 50, T_s = 0.000125)

   
   Disturbance observer of the grid voltage, designed in discrete time.

   The observer operates in coordinates rotating at the nominal grid angular frequency
   [#Nur2024]_. The grid-voltage estimate is corrected by the prediction error of the
   converter current, and the pole of the estimation-error dynamics is
   `exp(-alpha_o*T_s)`, see :doc:`/control/grid/grid-forming`. If the converter voltage
   is unknown, it is computed from the measured PCC voltage, assuming a constant
   converter current.

   :param par: Grid converter parameters.
   :type par: GridConverterPars
   :param alpha_o: Observer bandwidth (rad/s), defaults to 2*pi*50.
   :type alpha_o: float, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional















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
      :rtype: DisturbanceObserverOutputs















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, out)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


.. py:class:: DisturbanceObserverOutputs

   
   Feedback signals for the control system in the controller coordinates.
















   ..
       !! processed by numpydoc !!

.. py:class:: DualDisturbanceObserver(par, alpha_o = 2 * pi * 100, alpha_o_dc = 2 * pi * 60, T_s = 0.000125)

   Bases: :py:obj:`motulator.grid.control._gfm_observer.DisturbanceObserver`


   
   Disturbance observer of the grid voltage and the DC-bus power.

   This observer extends `DisturbanceObserver` with an estimate of the disturbance
   power, i.e., the external power fed to the DC bus minus the grid power and the
   resistive losses. The estimate is based on the energy balance of the DC-bus
   capacitor and the inductor [#Mou2025]_, and it is initially zero. If the converter
   voltage is unknown, the grid power is modeled as constant. This observer can be used
   in all the modes of `ObserverBasedGridController`.

   :param par: Grid converter parameters, including the capacitance `C_dc`.
   :type par: GridConverterPars
   :param alpha_o: Observer bandwidth of the grid voltage (rad/s), defaults to 2*pi*100.
   :type alpha_o: float, optional
   :param alpha_o_dc: Observer bandwidth of the disturbance power (rad/s), defaults to 2*pi*60.
   :type alpha_o_dc: float, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional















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
      :rtype: DualDisturbanceObserverOutputs















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, out)

      
      Update the states.
















      ..
          !! processed by numpydoc !!


.. py:class:: DualDisturbanceObserverOutputs

   Bases: :py:obj:`motulator.grid.control._gfm_observer.DisturbanceObserverOutputs`


   
   Feedback signals, including the disturbance power.
















   ..
       !! processed by numpydoc !!

.. py:class:: DualVoltageFormingReferenceGenerator(par, i_max, R_a = None, k_v = 2.0, alpha_dc = 2 * pi * 7.5)

   Bases: :py:obj:`motulator.grid.control._gfm_observer.GridFormingReferenceGeneratorBase`


   
   Current reference generator for the dual-voltage-forming mode.

   The DC-bus voltage and the converter voltage magnitude are controlled [#Mou2025]_.
   The control law and the current limitation are those of the grid-forming mode, see
   `GridFormingReferenceGenerator`. The active-power reference is the estimated
   external power fed to the DC bus, excluding the losses, corrected in proportion to
   the error of the DC-bus energy. The external power is obtained from the disturbance
   power given by `DualDisturbanceObserver`, so no cascaded DC-bus voltage controller
   is needed.

   :param par: Grid converter parameters, including the capacitance `C_dc`.
   :type par: GridConverterPars
   :param i_max: Maximum current (A), peak value.
   :type i_max: float
   :param R_a: Active resistance (Ω), defaults to `u_nom/i_max`.
   :type R_a: float | None, optional
   :param k_v: Voltage control gain, defaults to 2. The value `alpha_o/w_nom` can be used,
               where `alpha_o` is the observer bandwidth.
   :type k_v: float, optional
   :param alpha_dc: Approximate closed-loop bandwidth of the DC-bus energy control (rad/s), defaults
                    to 2*pi*7.5.
   :type alpha_dc: float, optional

   .. rubric:: References

   .. [#Mou2025] Mourouvin, Nurminen, Hinkkanen, Routimo, "Direct DC-bus control for
      grid-forming converters: Toward the concept of dual-voltage-forming converters,"
      IEEE Trans. Power Electron., 2025, https://doi.org/10.1109/TPEL.2025.3537332















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(u_dc_ref, v_c_ref, fbk, k_c)

      
      Compute the current reference.

      :param u_dc_ref: DC-bus voltage reference (V).
      :type u_dc_ref: float
      :param v_c_ref: Converter voltage magnitude reference (V).
      :type v_c_ref: float
      :param fbk: Feedback signals.
      :type fbk: DualDisturbanceObserverOutputs
      :param k_c: Current-control gain (Ω), which converts the feedback correction to the
                  current reference.
      :type k_c: float

      :returns: Reference signals with the limited converter current reference `i_c` in the
                controller coordinates and the limited active-power reference `p_g`.
      :rtype: References















      ..
          !! processed by numpydoc !!


.. py:class:: Feedbacks

   Bases: :py:obj:`motulator.common.control._base.ConverterFeedbacks`, :py:obj:`Protocol`


   
   Feedback signals of the grid converter control system.
















   ..
       !! processed by numpydoc !!

.. py:class:: GridController

   Bases: :py:obj:`motulator.common.control._base.InnerController`, :py:obj:`Protocol`


   
   Interface of the inner controllers of grid converters.

   The attribute `grid_forming` is True if the controller takes the AC voltage
   reference and False if it takes the reactive-power reference. The attribute
   `dc_bus_forming` is True if the controller takes the DC-bus voltage reference and
   False if it takes the active-power reference. The attributes are read at every
   sampling instant, so the mode can change during the operation.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(dc_ref, ac_ref, fbk, /)

      
      Compute the references from the external references and the feedback signals.

      The reference `dc_ref` is the active power or the DC-bus voltage, and `ac_ref`
      is the AC voltage or the reactive power, depending on the controller. The
      references include the sampling period `T_s` and the converter voltage reference
      `u_c` in the controller coordinates. A controller used with a DC-bus voltage
      controller gives also the limited active-power reference `p_g` for its
      anti-windup.















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute control output while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:property:: dc_bus_forming
      :type: bool


      
      True if the controller takes the DC-bus voltage reference.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas)

      
      Get the feedback signals.

      :param u_c_ab: Converter voltage (V) in stationary coordinates, averaged over the ongoing
                     sampling period, or None if unknown (e.g., with blocked gates).
      :type u_c_ab: complex | None
      :param meas: Measured signals.
      :type meas: Measurements

      :returns: Feedback signals for the control system.
      :rtype: Feedbacks















      ..
          !! processed by numpydoc !!


   .. py:property:: grid_forming
      :type: bool


      
      True if the controller takes the AC voltage reference.
















      ..
          !! processed by numpydoc !!


.. py:class:: GridConverterControlSystem(inner_ctrl, dc_bus_voltage_ctrl = None, pwm = None)

   Bases: :py:obj:`motulator.common.control._base.ConverterControlSystem`\ [\ :py:obj:`GridController`\ ]


   
   Grid converter control system.

   The inner controller (e.g., grid-following or grid-forming control) gets its
   references externally or, for the active power, from the DC-bus voltage controller.
   The feedback voltages and the modulation are described in `ConverterControlSystem`.

   :param inner_ctrl: Inner controller, e.g., grid-following or grid-forming control.
   :type inner_ctrl: GridController
   :param dc_bus_voltage_ctrl: DC-bus voltage controller, which gives the active-power reference. If not given,
                               the active-power reference is set externally. If the inner controller is DC-bus
                               forming, it controls the DC-bus voltage instead, and the integral state of this
                               controller follows the active-power reference of the inner controller.
   :type dc_bus_voltage_ctrl: DCBusVoltageController, optional
   :param pwm: Pulse-width modulator, defaults to `PWM()`.
   :type pwm: PWM, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute controller outputs based on feedback.
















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

      
      Sample the sensors.
















      ..
          !! processed by numpydoc !!


   .. py:method:: set_ac_voltage_ref(ref_fcn)

      
      Set the external AC voltage reference.

      :param ref_fcn: Converter voltage magnitude reference (V), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


   .. py:method:: set_dc_bus_voltage_ref(ref_fcn)

      
      Set the external DC-bus voltage reference.

      :param ref_fcn: DC-bus voltage reference (V), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


   .. py:method:: set_power_ref(ref_fcn)

      
      Set the external active-power reference.

      :param ref_fcn: Active-power reference (W), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


   .. py:method:: set_reactive_power_ref(ref_fcn)

      
      Set the external reactive-power reference.

      :param ref_fcn: Reactive-power reference (VAr), constant or a function of time.
      :type ref_fcn: float | Callable[[float], float]















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update controller states.
















      ..
          !! processed by numpydoc !!


.. py:class:: GridConverterPars

   
   Grid converter parameters for the control system.

   `ObserverBasedGridController` and its parts share these parameters. The object is
   immutable, since the parts compute their gains from the parameters when created.

   :param L: Total inductance estimate (H).
   :type L: float
   :param R: Total series resistance estimate (Ω), defaults to 0.
   :type R: float, optional
   :param C_dc: DC-bus capacitance estimate (F), required by `DualDisturbanceObserver` and
                `DualVoltageFormingReferenceGenerator`.
   :type C_dc: float | None, optional
   :param u_nom: Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
   :type u_nom: float, optional
   :param w_nom: Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
   :type w_nom: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: GridFollowingReferenceGenerator(par, i_max, R_a = None)

   
   Current reference generator for the grid-following mode.

   The active and reactive powers are controlled [#Nur2024]_. The current corresponding
   to the power references is computed using the grid-voltage estimate, and its
   magnitude is limited. The active resistance `R_a` is the gain of the current error
   in the control law, whose feedback correction is converted to the current reference
   of the transparent current control.

   :param par: Grid converter parameters.
   :type par: GridConverterPars
   :param i_max: Maximum current (A), peak value.
   :type i_max: float
   :param R_a: Active resistance (Ω), defaults to `0.25*u_nom/i_max`.
   :type R_a: float | None, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(p_g_ref, q_g_ref, fbk, k_c)

      
      Compute the current reference.

      :param p_g_ref: Active-power reference (W).
      :type p_g_ref: float
      :param q_g_ref: Reactive-power reference (VAr).
      :type q_g_ref: float
      :param fbk: Feedback signals.
      :type fbk: DisturbanceObserverOutputs
      :param k_c: Current-control gain (Ω), which converts the feedback correction to the
                  current reference.
      :type k_c: float

      :returns: Reference signals with the limited converter current reference `i_c` in the
                controller coordinates and the limited power references `p_g` and `q_g`.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      No states to update.
















      ..
          !! processed by numpydoc !!


.. py:class:: GridFormingReferenceGenerator(par, i_max, R_a = None, k_v = 1.0)

   Bases: :py:obj:`GridFormingReferenceGeneratorBase`


   
   Current reference generator for the grid-forming mode.

   The active power and the converter voltage magnitude are controlled [#Nur2024]_.
   This mode is of the reference-feedforward power-synchronization type, see
   `PowerSynchronizationController`. The feedback correction of the control law is
   converted to the current reference of the transparent current control. The
   correction of the reactive current is applied first, and the rest of the current
   limit `i_max` is available for the active current. The active-power reference is
   limited accordingly, similarly to [#Maa2026]_, which helps to maintain synchronism
   during grid-voltage sags.

   :param par: Grid converter parameters.
   :type par: GridConverterPars
   :param i_max: Maximum current (A), peak value.
   :type i_max: float
   :param R_a: Active resistance (Ω), defaults to `0.25*u_nom/i_max`.
   :type R_a: float | None, optional
   :param k_v: Voltage control gain, defaults to 1. The value `alpha_o/w_nom` can be used,
               where `alpha_o` is the observer bandwidth.
   :type k_v: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(p_g_ref, v_c_ref, fbk, k_c)

      
      Compute the current reference.

      :param p_g_ref: Active-power reference (W).
      :type p_g_ref: float
      :param v_c_ref: Converter voltage magnitude reference (V).
      :type v_c_ref: float
      :param fbk: Feedback signals.
      :type fbk: DisturbanceObserverOutputs
      :param k_c: Current-control gain (Ω), which converts the feedback correction to the
                  current reference.
      :type k_c: float

      :returns: Reference signals with the limited converter current reference `i_c` in the
                controller coordinates and the limited active-power reference `p_g`.
      :rtype: References















      ..
          !! processed by numpydoc !!


.. py:class:: GridFormingReferenceGeneratorBase(par, i_max, R_a, k_v)

   
   Base class for the reference generators of the grid-forming modes.

   The subclasses give the active-power reference in `compute_current_ref`. The control
   law, the current limitation, and the parameters are described in
   `GridFormingReferenceGenerator`.















   ..
       !! processed by numpydoc !!

   .. py:method:: update(ref, fbk)

      
      No states to update.
















      ..
          !! processed by numpydoc !!


.. py:class:: GridReferenceGenerator

   Bases: :py:obj:`Protocol`


   
   Interface of the current reference generators that select the mode.

   These generators are used in `ObserverBasedGridController`. The methods are those
   of `BaseCurrentReferenceGenerator`, except that the references given to
   `compute_current_ref` depend on the mode and that the current-control gain is also
   given. The type parameter is the type of the feedback signals, i.e., the output
   signals of the observer.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_current_ref(dc_ref, ac_ref, fbk, k_c, /)

      
      Compute the current reference.

      :param dc_ref: Active-power reference (W) or DC-bus voltage reference (V), depending on the
                     mode.
      :type dc_ref: float
      :param ac_ref: Converter voltage magnitude reference (V) or reactive-power reference (VAr),
                     depending on the mode.
      :type ac_ref: float
      :param fbk: Feedback signals, given by the observer.
      :type fbk: Fbk
      :param k_c: Current-control gain (Ω), which converts the feedback correction to the
                  current reference.
      :type k_c: float

      :returns: Reference signals with the limited converter current reference `i_c` in the
                controller coordinates and the limited active-power reference `p_g`, which
                the DC-bus voltage controller needs for its anti-windup.
      :rtype: References















      ..
          !! processed by numpydoc !!


   .. py:property:: dc_bus_forming
      :type: bool


      
      Mode of the DC side.

      True if the generator takes the DC-bus voltage reference and False if it takes
      the active-power reference.















      ..
          !! processed by numpydoc !!


   .. py:property:: grid_forming
      :type: bool


      
      Mode of the AC side.

      True if the generator takes the AC voltage reference and False if it takes the
      reactive-power reference.















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states.
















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

   The type parameter is the type of the output signals, e.g., `ObserverOutputs` or
   `DisturbanceObserverOutputs`. At every sampling instant, `compute_output` is called
   before the control law and `update` after it. An observer has states, so every
   controller needs its own. An observer designed for a sampling period has it as the
   attribute `T_s`, which must equal that of the controller.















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


   .. py:method:: update(T_s, out)

      
      Update the states, `out` given by `compute_output`.
















      ..
          !! processed by numpydoc !!


.. py:class:: ObserverBasedGridController(par, reference_gen, observer, alpha_c = 2 * pi * 400, T_s = 0.000125)

   
   Disturbance-observer-based controller for grid converters.

   This implements the control method described in [#Nur2024]_. The current reference
   given by the reference generator is realized with transparent current control, and
   the disturbance observer provides the integral action. The reference generator
   selects the grid-forming, grid-following, or dual-voltage-forming mode. The observer
   holds the states that the modes share, so the mode can be changed during the
   operation by replacing the attribute `reference_gen`. The dual-voltage-forming mode
   needs the signals of `DualDisturbanceObserver`, which can be used in all the modes.
   The type parameter is the type of the feedback signals.

   :param par: Grid converter parameters, the same as those of the parts.
   :type par: GridConverterPars
   :param reference_gen: Current reference generator, e.g., :class:`GridFormingReferenceGenerator`,
                         :class:`GridFollowingReferenceGenerator`, or
                         :class:`DualVoltageFormingReferenceGenerator`.
   :type reference_gen: GridReferenceGenerator[Fbk]
   :param observer: Observer, e.g., :class:`DisturbanceObserver` or
                    :class:`DualDisturbanceObserver`.
   :type observer: Observer[Fbk]
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*400.
   :type alpha_c: float, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional

   .. rubric:: References

   .. [#Nur2024] Nurminen, Mourouvin, Hinkkanen, Kukkola, "Multifunctional grid-forming
      converter control based on a disturbance observer," IEEE Trans. Power Electron.,
      2024, https://doi.org/10.1109/TPEL.2024.3433503

   .. [#Maa2026] Määttä, Hinkkanen, Nurminen, Karaca, Mourouvin, Kukkola, Harnefors,
      "Disturbance-observer-based grid-forming control for unbalanced grids," 2026,
      https://arxiv.org/abs/2608.11857















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(dc_ref, ac_ref, fbk)

      
      Compute references.

      The reference `dc_ref` is the active power or the DC-bus voltage, and `ac_ref`
      is the converter voltage magnitude or the reactive power, depending on the mode.















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute references while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:property:: dc_bus_forming
      :type: bool


      
      True if the mode takes the DC-bus voltage reference.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas)

      
      Get the feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:property:: grid_forming
      :type: bool


      
      True if the mode takes the AC voltage reference.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process controller time series.
















      ..
          !! processed by numpydoc !!


   .. py:property:: reference_gen
      :type: motulator.grid.control._base.GridReferenceGenerator[Fbk]


      
      Reference generator, which can be replaced during the operation.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: ObserverOutputs

   
   Feedback signals for the control system in estimated PCC voltage coordinates.
















   ..
       !! processed by numpydoc !!

.. py:class:: PLL(u_nom = sqrt(2 / 3) * 400, w_nom = 2 * pi * 50, alpha_pll = 2 * pi * 20)

   
   Phase-locked loop including the PCC voltage filtering.

   The PLL operates in the estimated PCC voltage coordinates. It also low-pass filters
   the d component of the measured PCC voltage, which equals the voltage magnitude when
   the PLL is locked, with the bandwidth `2*alpha_pll`.

   :param u_nom: Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
   :type u_nom: float, optional
   :param w_nom: Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
   :type w_nom: float, optional
   :param alpha_pll: PLL frequency-tracking bandwidth (rad/s), defaults to 2*pi*20.
   :type alpha_pll: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(u_c_ab, meas)

      
      Compute the feedback signals for the control system.

      :param u_c_ab: Converter voltage (V) in stationary coordinates, not used.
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


.. py:class:: PowerSynchronizationController(i_max, R = 0.0, u_nom = sqrt(2 / 3) * 400, w_nom = 2 * pi * 50, R_a = None, w_b = 2 * pi * 5, T_s = 0.000125)

   
   Reference-feedforward power-synchronization controller.

   This implements the reference-feedforward power-synchronization control [#Har2020]_.
   Gate blocking is not supported, since the controller synchronizes with the grid
   through the active power.

   :param i_max: Maximum current (A), peak value.
   :type i_max: float
   :param R: Total series resistance estimate (Ω), defaults to 0.
   :type R: float, optional
   :param u_nom: Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
   :type u_nom: float, optional
   :param w_nom: Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
   :type w_nom: float, optional
   :param R_a: Active resistance (Ω), defaults to `0.25*u_nom/i_max`.
   :type R_a: float | None, optional
   :param w_b: Bandwidth (rad/s) of the low-pass filter of the converter current, defaults to
               2*pi*5.
   :type w_b: float, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional

   .. rubric:: References

   .. [#Har2020] Harnefors, Rahman, Hinkkanen, Routimo, "Reference-feedforward
      power-synchronization control," IEEE Trans. Power Electron., 2020,
      https://doi.org/10.1109/TPEL.2020.2970991















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(p_g_ref, v_c_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Raise TypeError, since the controller does not support gate blocking.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas)

      
      Get the feedback signals.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Keep the time series in the controller coordinates.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update states.
















      ..
          !! processed by numpydoc !!


.. py:class:: PowerSynchronizationFeedbacks

   
   Feedback signals for the control system in synchronous coordinates.
















   ..
       !! processed by numpydoc !!

.. py:class:: References

   
   Reference signals of the grid converter controllers, NaN if not used.
















   ..
       !! processed by numpydoc !!

.. py:class:: SequenceObserverBasedGridController(i_max, i_d_max, L, R = 0.0, u_nom = sqrt(2 / 3) * 400, w_nom = 2 * pi * 50, R_a = None, k_v = 1.0, k_n = 2.0, w_o = 2 * pi * 50, zeta_o = 1.0, alpha_c = 2 * pi * 300, alpha_l = 2 * pi * 50, T_s = 0.000125)

   
   Sequence-separated disturbance-observer-based grid-forming controller.

   This implements the grid-forming mode of the control method described in
   [#Maa2026]_, with transparent current control. The positive-sequence active power
   and converter-voltage magnitude are controlled, while the negative-sequence
   converter voltage is suppressed. The disturbance observer estimates the positive-
   and negative-sequence grid voltages. The active-power reference is limited to a
   realizable level, prioritizing the reactive and negative-sequence currents, and the
   sequence current references are limited such that the peak phase current does not
   exceed `i_max`.

   :param i_max: Maximum current (A), peak value.
   :type i_max: float
   :param i_d_max: Maximum active current (A), peak value, for the active-power reference
                   limitation. It should be somewhat below `i_max`, e.g., 1.1 p.u. when `i_max` is
                   1.3 p.u., so that the current limit is not reached in steady state.
   :type i_d_max: float
   :param L: Total inductance estimate (H).
   :type L: float
   :param R: Total series resistance estimate (Ω), defaults to 0.
   :type R: float, optional
   :param u_nom: Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
   :type u_nom: float, optional
   :param w_nom: Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
   :type w_nom: float, optional
   :param R_a: Active resistance (Ω), defaults to `0.2*u_nom/i_max`.
   :type R_a: float | None, optional
   :param k_v: Voltage control gain, defaults to 1.
   :type k_v: float, optional
   :param k_n: Negative-sequence voltage gain, defaults to 2.
   :type k_n: float, optional
   :param w_o: Observer natural frequency (rad/s), defaults to 2*pi*50.
   :type w_o: float, optional
   :param zeta_o: Observer damping ratio, defaults to 1.
   :type zeta_o: float, optional
   :param alpha_c: Current-control bandwidth (rad/s), defaults to 2*pi*300.
   :type alpha_c: float, optional
   :param alpha_l: Power-limitation bandwidth (rad/s), defaults to 2*pi*50.
   :type alpha_l: float, optional
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional

   .. rubric:: Notes

   The controller compensates for the computational and zero-order-hold delays itself
   (`k_comp = 0`) by advancing the angle of the positive-sequence voltage reference by
   `1.5*w_nom*T_s` and retarding that of the negative sequence by the same angle.















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(p_g_ref, v_c_ref, fbk)

      
      Compute references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute references while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(u_c_ab, meas)

      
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


.. py:class:: SequenceObserverOutputs

   
   Feedback signals for the control system in synchronous coordinates.
















   ..
       !! processed by numpydoc !!

.. py:class:: SequenceReferences

   Bases: :py:obj:`motulator.grid.control._common.References`


   
   Reference signals, including the sequence components.
















   ..
       !! processed by numpydoc !!

