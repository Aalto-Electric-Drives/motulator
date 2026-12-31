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
   motulator.common.control.ControlLaw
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


.. py:class:: ControlSystem

   
   Base class for control systems.

   The type parameters are the types of the model, the measurements, the reference
   signals, and the feedback signals. The control loop, see `run_control_loop`, returns
   the sampling period and the command to the converter, see `get_command`. The signals
   of each step are saved and converted into time series by `post_process`.

   The gates of the converter can be blocked with `set_enable`, see
   `compute_standby_output`.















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

      
      Run the control loop with the gate enable `enabled` set by `__call__`.
















      ..
          !! processed by numpydoc !!


   .. py:method:: save(t, **signal_groups)

      
      Save a single timestep of data.

      The signals can vary between the timesteps, e.g., if a part of the controller is
      replaced. A signal is NaN at the timesteps in which it is not given.















      ..
          !! processed by numpydoc !!


   .. py:method:: set_enable(enable)

      
      Set the gate enable.

      :param enable: Gate enable, constant or a function of time, evaluated at the sampling
                     instants.
      :type enable: bool | Callable[[float], bool]















      ..
          !! processed by numpydoc !!


   .. py:method:: start(t)

      
      Start at the sampling instant `t`, or continue if already run.
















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

      NaN duty ratios, e.g., due to a reference that is not given, stop the
      simulation.















      ..
          !! processed by numpydoc !!


   .. py:method:: modulate(T_s, u_ref, fbk)

      
      Compute the duty ratios from the voltage reference.

      The reference is in the controller coordinates. Its angle is advanced by
      `k_comp*T_s*w_c`.















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process()

      
      Convert the stored signals to time series and post-process them.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the controller states.
















      ..
          !! processed by numpydoc !!


.. py:class:: ConverterFeedbacks

   Bases: :py:obj:`Protocol`


   
   Feedback signals used in the modulation.
















   ..
       !! processed by numpydoc !!

.. py:class:: ConverterReferences

   Bases: :py:obj:`References`, :py:obj:`Protocol`


   
   Reference signals of a converter control system.
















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
      is `u`, e.g., the back-EMF of a machine at zero current.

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


   
   Interface of the inner controllers.
















   ..
       !! processed by numpydoc !!

   .. py:property:: k_comp
      :type: float


      
      Angle-advance factor, see :class:`ConverterControlSystem`.
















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


.. py:class:: RateLimiter(rate_limit = inf)

   
   Rate limiter.

   :param rate_limit: Rate limit (unit of the signal per second), defaults to `inf`. The output starts
                      from zero.
   :type rate_limit: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: References

   Bases: :py:obj:`Protocol`


   
   Reference signals of a control system.
















   ..
       !! processed by numpydoc !!

.. py:class:: TimeSeries

   
   Container for control system's discrete-time data.

   Each signal group saved by `ControlSystem.save` becomes an attribute in
   `ControlSystem.post_process`, e.g., `fbk` and `ref`.















   ..
       !! processed by numpydoc !!

