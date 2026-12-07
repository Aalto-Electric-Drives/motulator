motulator.common.control
========================

.. py:module:: motulator.common.control

.. autoapi-nested-parse::

   
   Common control functions and classes.
















   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.common.control.ComplexPIController
   motulator.common.control.ControlSystem
   motulator.common.control.ConverterControlSystem
   motulator.common.control.ConverterFeedbacks
   motulator.common.control.ConverterReferences
   motulator.common.control.DiscreteComplexController
   motulator.common.control.InnerController
   motulator.common.control.InverterNonlinearity
   motulator.common.control.PIController
   motulator.common.control.PWM
   motulator.common.control.RateLimiter
   motulator.common.control.References
   motulator.common.control.TimeSeries


Package Contents
----------------

.. py:class:: ComplexPIController(k_p, k_i, k_t = None)

   
   2DOF synchronous-frame complex-vector PI controller.

   This implements a discrete-time 2DOF synchronous-frame complex-vector PI controller
   [#Bri2000]_. The continuous-time counterpart of the controller is::

       u = k_t*i_ref - k_p*i + (k_i + 1j*w_c*k_t)/s*(i_ref - i) + u_ff

   where `u` is the controller output, `i_ref` is the reference signal, `i` is the
   feedback signal, `w_c` is the angular speed of synchronous coordinates, `u_ff` is
   the feedforward signal, and `1/s` refers to integration. The standard PI controller
   is obtained by setting ``k_t = k_p``. The integrator anti-windup is implemented
   based on the realized controller output.

   :param k_p: Proportional gain.
   :type k_p: float
   :param k_i: Integral gain.
   :type k_i: float
   :param k_t: Reference-feedforward gain, defaults to `k_p`.
   :type k_t: float, optional

   .. rubric:: Notes

   This controller can be used, e.g., as a current controller. In this case, `i`
   corresponds to the stator current and `u` to the stator voltage.

   .. rubric:: References

   .. [#Bri2000] Briz, Degner, Lorenz, "Analysis and design of current regulators using
      complex vectors," IEEE Trans. Ind. Appl., 2000, https://doi.org/10.1109/28.845057















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(i_ref, i, u_ff = 0j)

      
      Compute the controller output.

      :param i_ref: Reference signal.
      :type i_ref: complex
      :param i: Feedback signal.
      :type i: complex
      :param u_ff: Feedforward signal, defaults to 0.
      :type u_ff: complex, optional

      :returns: **u** -- Controller output.
      :rtype: complex















      ..
          !! processed by numpydoc !!


   .. py:method:: preset(u, w_c)

      
      Preset the integral state to the steady state of the output.

      In the steady state, the reference and feedback signals are zero, and the output
      is `u`, e.g., the back-EMF of a machine at zero current.

      :param u: Controller output.
      :type u: complex
      :param w_c: Angular speed (rad/s) of the coordinates, not needed in this design.
      :type w_c: float















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, u, w_c)

      
      Update the integral state.

      :param T_s: Sampling period (s).
      :type T_s: float
      :param u: Realized (limited) controller output.
      :type u: complex
      :param w_c: Angular speed (rad/s) of the coordinates.
      :type w_c: float















      ..
          !! processed by numpydoc !!


.. py:class:: ControlSystem

   
   Base class for control systems.

   The type parameters are the types of the model, the measurements, the reference
   signals, and the feedback signals. The control loop, see `run_control_loop`, returns
   the sampling period and the command to the converter, see `get_command`. The signals
   of each step are saved and converted into time series by `post_process`.

   The gates of the converter can be blocked with `set_enable`. While the gates are
   blocked, the control system runs its control loop with `compute_standby_output` in
   place of `compute_output`, so that its observers keep running, and the model holds
   the switches open.















   ..
       !! processed by numpydoc !!

   .. py:method:: clear_data()

      
      Clear all stored data.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_output(fbk)
      :abstractmethod:


      
      Compute controller output based on feedback.
















      ..
          !! processed by numpydoc !!


   .. py:method:: compute_standby_output(fbk)

      
      Compute controller output while the gates are blocked.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_command(ref)
      :abstractmethod:


      
      Extract the sampling period and the converter command from the references.

      The modulator of the converter converts the command into the gate states, see
      `motulator.common.model.ControlledConverter`. The command of a voltage-source
      converter consists of the duty ratios.















      ..
          !! processed by numpydoc !!


   .. py:method:: get_enable()

      
      Evaluate the gate enable at the controller time.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_feedback(meas)
      :abstractmethod:


      
      Get the feedback signals from the measurements.
















      ..
          !! processed by numpydoc !!


   .. py:method:: get_measurement(mdl)
      :abstractmethod:


      
      Get measurements from the model.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process()

      
      Convert stored lists to numpy arrays.
















      ..
          !! processed by numpydoc !!


   .. py:method:: run_control_loop(mdl)

      
      Run the default control loop, can be overridden.

      An override uses the gate enable `enabled`, which the call of the control system
      has set for the sampling instant, and does not evaluate `get_enable` again.















      ..
          !! processed by numpydoc !!


   .. py:method:: save(t, **signal_groups)

      
      Save a single timestep of data.
















      ..
          !! processed by numpydoc !!


   .. py:method:: set_enable(enable)

      
      Set the gate enable.

      :param enable: Gate enable, constant or a function of time, evaluated at the sampling
                     instants.
      :type enable: bool | Callable[[float], bool]















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Advance the controller time by the sampling period.
















      ..
          !! processed by numpydoc !!


.. py:class:: ConverterControlSystem(inner_ctrl, pwm)

   Bases: :py:obj:`ControlSystem`


   
   Base class for control systems of voltage-source converters.

   The control system runs an inner controller (e.g., current-vector control of a
   machine or grid-forming control), which it updates at every sampling instant and
   whose post-processing it applies to the time series. The observer of the inner
   controller gets the realized converter voltage of the ongoing sampling period, while
   the feedback voltage for the control laws is the realized voltage averaged over the
   previous and the ongoing sampling periods. Before the modulation, the angle of the
   voltage reference is advanced by `k_comp*T_s*w_c`, where `k_comp` is given by the
   inner controller. The value 1.5 compensates for the computational delay of one
   sampling period and the delay of half a sampling period caused by the zero-order
   hold of the PWM [#Bae2003]_. The value 0 means that the angle is not advanced, which
   is used if the controller takes the delays into account itself, e.g., in a direct
   discrete-time design.

   :param inner_ctrl: Inner controller.
   :type inner_ctrl: InnerController
   :param pwm: Pulse-width modulator.
   :type pwm: PWM

   .. rubric:: References

   .. [#Bae2003] Bae, Sul, "A compensation method for time delay of full-digital
      synchronous frame current regulator of PWM AC drives," IEEE Trans. Ind. Appl.,
      2003, https://doi.org/10.1109/TIA.2003.810660















   ..
       !! processed by numpydoc !!

   .. py:method:: get_command(ref)

      
      Extract the sampling period and the duty ratios from the references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: modulate(T_s, u_ref, fbk)

      
      Compute the duty ratios from the voltage reference.

      The reference is in the controller coordinates. Its angle is advanced by
      `k_comp*T_s*w_c`. Subclasses can override this method, e.g., to control an
      output filter.















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process()

      
      Convert the stored signals to time series, post-processed by the inner
      controller.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the controller states.
















      ..
          !! processed by numpydoc !!


.. py:class:: ConverterFeedbacks

   Bases: :py:obj:`Protocol`


   
   Protocol defining the feedback signals used in the modulation.
















   ..
       !! processed by numpydoc !!

.. py:class:: ConverterReferences

   Bases: :py:obj:`References`, :py:obj:`Protocol`


   
   Protocol defining the reference signals of converter control systems.
















   ..
       !! processed by numpydoc !!

.. py:class:: DiscreteComplexController(alpha_c, T_s)

   
   Direct discrete-time 2DOF complex-vector controller.

   This implements a 2DOF complex-vector controller designed directly in discrete time
   [#Awa2019a]_. The controlled system is an integrator in coordinates rotating at the
   angular speed `w_c`. Its hold-equivalent model, including the computational delay of
   one sampling period, is::

       i(k + 1) = Phi*(i(k) + T_s*u(k))
       u(k + 1) = Phi*u_lim(k)

   where `i` is the feedback signal, `u` is the realized output, `u_lim` is the limited
   controller output, and ``Phi = exp(-1j*w_c*T_s)``. The design gives the
   reference-tracking dynamics ``i(k) = (1 - beta)/(z*(z - beta))*i_ref(k)``, where
   ``beta = exp(-alpha_c*T_s)``. The integral action compensates for disturbances.
   Since the design includes the delays, the angle of the output must not be advanced
   (`k_comp = 0` in the control system).

   :param alpha_c: Reference-tracking bandwidth (rad/s).
   :type alpha_c: float
   :param T_s: Sampling period (s).
   :type T_s: float

   .. rubric:: References

   .. [#Awa2019a] Awan, Saarakkala, Hinkkanen, "Flux-linkage-based current control of
      saturated synchronous motors," IEEE Trans. Ind. Appl., 2019,
      https://doi.org/10.1109/TIA.2019.2919258















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(i_ref, i)

      
      Compute the controller output.

      :param i_ref: Reference signal.
      :type i_ref: complex
      :param i: Feedback signal.
      :type i: complex

      :returns: **u** -- Controller output.
      :rtype: complex















      ..
          !! processed by numpydoc !!


   .. py:method:: preset(u, w_c)

      
      Preset the integral state to the steady state of the output.

      In the steady state, the reference and feedback signals are zero, and the output
      is `u`, e.g., the back-EMF of a machine at zero current. The limited output of
      the previous sampling period is kept, since it has been realized. Hence, the
      next output equals `u` only if the previous one did, and otherwise it also
      compensates for their difference.

      :param u: Controller output.
      :type u: complex
      :param w_c: Angular speed of the coordinates (rad/s).
      :type w_c: float















      ..
          !! processed by numpydoc !!


   .. py:method:: update(T_s, u, w_c)

      
      Update the states.

      :param T_s: Sampling period (s), which must equal the design value.
      :type T_s: float
      :param u: Limited controller output.
      :type u: complex
      :param w_c: Angular speed of the coordinates (rad/s).
      :type w_c: float















      ..
          !! processed by numpydoc !!


.. py:class:: InnerController

   Bases: :py:obj:`Protocol`


   
   Protocol defining the interface shared by the inner controllers.
















   ..
       !! processed by numpydoc !!

   .. py:method:: post_process(ts)

      
      Post-process the controller time series.

      If the signals are transformed to other coordinates, `fbk.theta_c` is updated to
      the angle of these coordinates. The angular speed `fbk.w_c` is not updated,
      i.e., it remains that of the controller coordinates, which equals that of the
      new coordinates in steady state.















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the controller states.
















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


.. py:class:: RateLimiter(rate_limit = inf)

   
   Rate limiter.

   :param rate_limit: Rate limit (unit of the signal per second), defaults to `inf`. The output starts
                      from zero.
   :type rate_limit: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: References

   Bases: :py:obj:`Protocol`


   
   Protocol defining the interface for reference signals.
















   ..
       !! processed by numpydoc !!

.. py:class:: TimeSeries

   
   Container for control system's discrete-time data.

   Each signal group saved by `ControlSystem.save` becomes an attribute in
   `ControlSystem.post_process`, e.g., `fbk` and `ref`.















   ..
       !! processed by numpydoc !!

