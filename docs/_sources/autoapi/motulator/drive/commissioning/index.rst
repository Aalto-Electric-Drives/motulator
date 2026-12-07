motulator.drive.commissioning
=============================

.. py:module:: motulator.drive.commissioning

.. autoapi-nested-parse::

   
   Standstill self-commissioning of machine drives.

   The control system `StandstillTestControlSystem` runs a controller of the tests, which
   excites the machine at standstill, while the voltages and the currents are logged.
   `PulseTestController` runs the bipolar voltage pulse tests of synchronous machines,
   and `SingleAxisTestController` runs single-axis current steps and sinusoidal steps,
   e.g., the tests of induction machines. The parameters are fitted to the logged data
   afterwards.















   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.drive.commissioning.ConverterVoltageError
   motulator.drive.commissioning.CurrentStep
   motulator.drive.commissioning.DCStepData
   motulator.drive.commissioning.FluxIntegrationData
   motulator.drive.commissioning.ImpedanceData
   motulator.drive.commissioning.LeakageData
   motulator.drive.commissioning.PulseTest
   motulator.drive.commissioning.PulseTestController
   motulator.drive.commissioning.PulseTestData
   motulator.drive.commissioning.PulseTestReferences
   motulator.drive.commissioning.SingleAxisTestController
   motulator.drive.commissioning.SingleAxisTestReferences
   motulator.drive.commissioning.SinusoidalStep
   motulator.drive.commissioning.StandstillTestControlSystem
   motulator.drive.commissioning.StandstillTestController
   motulator.drive.commissioning.StandstillTestFeedbacks


Functions
---------

.. autoapisummary::

   motulator.drive.commissioning.estimate_d_axis
   motulator.drive.commissioning.fit_converter_voltage_error
   motulator.drive.commissioning.fit_pmsyrm_saturation_model
   motulator.drive.commissioning.fit_rotor_impedance
   motulator.drive.commissioning.fit_saturation_model
   motulator.drive.commissioning.fit_stator_inductance
   motulator.drive.commissioning.fit_stator_resistance
   motulator.drive.commissioning.get_dc_step_data
   motulator.drive.commissioning.get_flux_integration_data
   motulator.drive.commissioning.get_impedance_data
   motulator.drive.commissioning.get_leakage_data
   motulator.drive.commissioning.get_pulse_test_data
   motulator.drive.commissioning.plot_converter_voltage_error
   motulator.drive.commissioning.plot_flux_map_comparison
   motulator.drive.commissioning.plot_leakage_inductance
   motulator.drive.commissioning.plot_pulse_tests
   motulator.drive.commissioning.plot_rotor_impedance
   motulator.drive.commissioning.plot_single_axis_tests
   motulator.drive.commissioning.plot_stator_inductance
   motulator.drive.commissioning.resolve_pm_polarity
   motulator.drive.commissioning.rotor_branch_impedance


Package Contents
----------------

.. py:class:: ConverterVoltageError

   
   Voltage error of the converter as a function of the phase currents.

   The dead time, the switching delays, and the threshold voltage of the power
   semiconductor devices reduce the voltage of a phase by ``u_delta*sign(i)``, where
   `i` is the phase current and `sign` is the current-direction function, see
   `SmoothSign`. The voltage error holds at the switching frequency and the DC-bus
   voltage at which it is identified. This model is a duty-ratio error, which can be
   given to `PWM` for the compensation. The compensation is too large in a leg that is
   clamped to a DC rail, as in discontinuous PWM and in overmodulation, since the dead
   time causes no voltage error in such a leg.

   :param u_delta: Voltage error (V) of a phase that is approached at high currents.
   :type u_delta: float
   :param sign: Current-direction function.
   :type sign: ~motulator.common.utils.SmoothSign















   ..
       !! processed by numpydoc !!

   .. py:method:: voltage(i_s)

      
      Compute the space vector of the voltage error.

      :param i_s: Stator current (A) in stationary coordinates.
      :type i_s: complex | ndarray

      :returns: Voltage error (V) in stationary coordinates.
      :rtype: complex | ndarray















      ..
          !! processed by numpydoc !!


.. py:class:: CurrentStep

   
   Step of the controlled DC current.

   :param i_s: Current reference (A) along the axis of the tests.
   :type i_s: float
   :param t: Duration (s).
   :type t: float















   ..
       !! processed by numpydoc !!

.. py:class:: DCStepData

   
   DC values of the current steps, one for each current magnitude.

   :param i_s: DC stator current (A) in stationary coordinates, in the positive direction of
               the axis of the tests.
   :type i_s: ndarray
   :param u_s: DC stator voltage (V) in stationary coordinates at the DC current.
   :type u_s: ndarray















   ..
       !! processed by numpydoc !!

.. py:class:: FluxIntegrationData

   
   Results of the flux-integration tests, one for each current magnitude.

   :param i_s: DC current (A) in the positive direction.
   :type i_s: ndarray
   :param psi_s: Flux linkage (Vs) at the DC current.
   :type psi_s: ndarray
   :param u_s: DC voltage (V) at the DC current.
   :type u_s: ndarray















   ..
       !! processed by numpydoc !!

.. py:class:: ImpedanceData

   
   Results of the sinusoidal steps.

   :param f: Frequency (Hz).
   :type f: ndarray
   :param i_s: DC-bias current (A).
   :type i_s: ndarray
   :param i_1: Amplitude (A) of the sinusoidal current.
   :type i_1: ndarray
   :param Z_s: Stator impedance (Ω), the voltage phasor divided by the current phasor.
   :type Z_s: ndarray















   ..
       !! processed by numpydoc !!

.. py:class:: LeakageData

   
   Leakage inductances of the sinusoidal steps.

   :param i_r: Amplitude (A) of the sinusoidal rotor current.
   :type i_r: ndarray
   :param L_ell: Leakage inductance (H).
   :type L_ell: ndarray















   ..
       !! processed by numpydoc !!

.. py:class:: PulseTest

   
   Bipolar voltage pulse test.

   The voltage of each excited axis alternates between the positive and the negative
   test voltage, and it is reversed when the current of the axis exceeds its limit. A
   test exciting one axis gives its self-axis saturation characteristics, and a test
   exciting both axes gives the cross-saturation characteristics.

   :param u_d: Test-voltage magnitude (V) of the d axis, defaults to 0 (not excited).
   :type u_d: float, optional
   :param u_q: Test-voltage magnitude (V) of the q axis, defaults to 0 (not excited).
   :type u_q: float, optional
   :param i_d_max: Current limit (A) of the d axis, defaults to 0.
   :type i_d_max: float, optional
   :param i_q_max: Current limit (A) of the q axis, defaults to 0.
   :type i_q_max: float, optional
   :param N: Number of complete cycles of each excited axis, defaults to 2.
   :type N: int, optional
   :param k_pre: Relative current limit of an initial and a final q-axis pulse in the negative
                 direction, defaults to 0 (no such pulses). The final pulse is applied if the q
                 axis is the last one to complete its cycles. In a machine with PMs, these
                 pulses make the speed of a free rotor zero at the current peaks and after the
                 test if the torque is proportional to the q-axis current, the resistive voltage
                 drop is negligible, and the magnetic energy of the q axis at the current
                 ``k_pre*i_q_max`` is half of that at `i_q_max`, e.g., ``k_pre = 1/sqrt(2)``
                 without saturation.
   :type k_pre: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: PulseTestController(tests, T_s = 0.000125, theta = 0.0, t_pause = 0.02)

   Bases: :py:obj:`motulator.drive.commissioning._standstill_test.StandstillTestController`


   
   Sequence of bipolar voltage pulse tests at standstill.

   This controller runs the tests of the standstill identification method [#Hin2017]_,
   see `PulseTest`, whose d and q axes are the axes of the coordinates at the angle
   `theta`. A test begins at zero current. Its complete cycles, marked by the reference
   signal `cycles`, last from the first voltage reversals of the excited axes until
   each of them has completed its cycles. Then, the currents are driven to zero, and
   the voltage is zero for the time `t_pause`. The flux linkages are computed
   afterwards, see `get_pulse_test_data`.

   :param tests: Tests in the order they are run.
   :type tests: Sequence[PulseTest]
   :param T_s: Sampling period (s), defaults to 125e-6.
   :type T_s: float, optional
   :param theta: Angle (rad) of the coordinates of the tests in stationary coordinates, e.g.,
                 the estimated electrical angle of the d axis, defaults to 0.
   :type theta: float, optional
   :param t_pause: Zero-voltage time (s) after each test, at least one sampling period, defaults
                   to 0.02.
   :type t_pause: float, optional

   .. rubric:: References

   .. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless
      self-commissioning of synchronous reluctance motors at standstill without rotor
      locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute the voltage reference and advance the sequence of the tests.
















      ..
          !! processed by numpydoc !!


   .. py:property:: done
      :type: bool


      
      All the tests have been completed.
















      ..
          !! processed by numpydoc !!


.. py:class:: PulseTestData

   
   Samples of the complete cycles of the pulse tests.

   :param t: Sampling instants (s).
   :type t: ndarray
   :param i_s_dq: Stator current (A).
   :type i_s_dq: ndarray
   :param psi_s_dq: Stator flux linkage (Vs).
   :type psi_s_dq: ndarray
   :param theta_m: Electrical rotor angle (rad), see `get_pulse_test_data`.
   :type theta_m: ndarray
   :param test: Index of the test.
   :type test: ndarray
   :param theta_m_end: Electrical rotor angle (rad) at the end of the time series.
   :type theta_m_end: float















   ..
       !! processed by numpydoc !!

.. py:class:: PulseTestReferences

   Bases: :py:obj:`motulator.drive.control._common.References`


   
   Reference signals of the pulse tests.
















   ..
       !! processed by numpydoc !!

.. py:class:: SingleAxisTestController(steps, L, alpha_c = 2 * pi * 50, T_s = 0.00025, theta = 0.0)

   Bases: :py:obj:`motulator.drive.commissioning._standstill_test.StandstillTestController`


   
   Sequence of single-axis tests at standstill.

   This controller runs the steps along the axis of the tests at the angle `theta` in
   stationary coordinates. In the current steps, the current of the perpendicular axis
   is controlled to zero. For an induction machine, the steps are the tests of the
   standstill identification method [#Mol2021]_. The excitation of one axis produces no
   torque, so the rotor stays at standstill. For a synchronous machine, a current step
   moves a free rotor such that its d axis aligns with the axis of the tests (parking),
   and the DC voltages of current steps give the stator resistance [#Hin2017]_.

   The current is controlled by means of a PI controller, which is tuned using a rough
   estimate of the inductance. The bandwidth should be low to ensure stability. The
   integral of the current error over a current step is the change of the DC voltage
   divided by the integral gain, which keeps the error of the flux-integration test
   small. The reference signal `step` gives the ongoing step. For a sinusoidal step,
   `f` gives the realized frequency, and `dft` marks the samples of its last `N`
   periods. The characteristics are identified afterwards, see
   `get_flux_integration_data` and `get_impedance_data`.

   :param steps: Steps in the order they are run, the first one being a current step.
   :type steps: Sequence[CurrentStep | SinusoidalStep]
   :param L: Rough estimate (H) of the inductance seen by the current control, e.g., the
             leakage inductance of an induction machine.
   :type L: float
   :param alpha_c: Bandwidth (rad/s) of the current control, defaults to 2*pi*50.
   :type alpha_c: float, optional
   :param T_s: Sampling period (s), defaults to 250e-6.
   :type T_s: float, optional
   :param theta: Angle (rad) of the axis of the tests in stationary coordinates, defaults to 0.
   :type theta: float, optional

   .. rubric:: References

   .. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill
      identification of an induction motor model including deep-bar and saturation
      characteristics," IEEE Trans. Ind. Appl., 2021,
      https://doi.org/10.1109/TIA.2021.3089458















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)

      
      Compute the voltage reference.
















      ..
          !! processed by numpydoc !!


   .. py:property:: done
      :type: bool


      
      All the steps have been completed.
















      ..
          !! processed by numpydoc !!


   .. py:property:: duration
      :type: float


      
      Duration (s) of the steps, including the sample that ends the last step.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the current controller in a current step and advance the steps.
















      ..
          !! processed by numpydoc !!


.. py:class:: SingleAxisTestReferences

   Bases: :py:obj:`motulator.drive.control._common.References`


   
   Reference signals of the single-axis tests.
















   ..
       !! processed by numpydoc !!

.. py:class:: SinusoidalStep

   
   Sinusoidal voltage superimposed on the DC voltage.

   The current controller is held, and the sinusoidal voltage is added to its integral
   state, i.e., to the DC voltage that keeps the current of the preceding current step.
   Unlike the controller output, the integral state filters the measurement noise. The
   period is rounded to an integer number of sampling periods.

   :param f: Frequency (Hz).
   :type f: float
   :param u_1: Positive amplitude (V).
   :type u_1: float
   :param N: Number of periods used for computing the phasors, defaults to 10.
   :type N: int, optional
   :param N_settle: Number of periods before them, defaults to 5.
   :type N_settle: int, optional















   ..
       !! processed by numpydoc !!

.. py:class:: StandstillTestControlSystem(inner_ctrl, pwm = None)

   Bases: :py:obj:`motulator.drive.control._base.DriveControlSystem`\ [\ :py:obj:`StandstillTestController`\ ]


   
   Control system for the standstill tests.

   The measured current and the realized voltage are transformed to the coordinates of
   the tests, see `StandstillTestController`. Gate blocking is not supported.

   :param inner_ctrl: Controller of the tests, e.g., `PulseTestController` or
                      `SingleAxisTestController`.
   :type inner_ctrl: StandstillTestController
   :param pwm: Pulse-width modulator, defaults to `PWM()`.
   :type pwm: ~motulator.common.control.PWM, optional















   ..
       !! processed by numpydoc !!

.. py:class:: StandstillTestController(T_s, theta)

   
   Base class for the controllers of the standstill tests.

   The tests are run in coordinates at a fixed angle in stationary coordinates. A
   subclass implements `compute_output` and, if it has states, `update`.

   :param T_s: Sampling period (s).
   :type T_s: float
   :param theta: Angle (rad) of the coordinates of the tests in stationary coordinates.
   :type theta: float















   ..
       !! processed by numpydoc !!

   .. py:method:: compute_output(fbk)
      :abstractmethod:


      
      Compute the references.
















      ..
          !! processed by numpydoc !!


   .. py:method:: post_process(ts)

      
      Post-process the controller time series, not needed here.
















      ..
          !! processed by numpydoc !!


   .. py:method:: update(ref, fbk)

      
      Update the states, none by default.
















      ..
          !! processed by numpydoc !!


.. py:class:: StandstillTestFeedbacks

   
   Feedback signals of the standstill tests.
















   ..
       !! processed by numpydoc !!

.. py:function:: estimate_d_axis(data, pm = False)

   
   Estimate the direction of the d axis from the saliency.

   The tests excite two perpendicular axes, e.g., ``PulseTest(u_d=...)`` and
   ``PulseTest(u_q=...)``, with currents small enough that the characteristics are
   linear and that the torque leaves the rotor practically still, e.g., with current
   limits of a few percent of the base current for a rotor of low inertia. The inverse
   ``G`` of the incremental inductance matrix in the coordinates of the tests is fitted
   to the samples by means of linear least squares, ``i_s = G psi_s``. The direction of
   the minimum incremental inductance, i.e., the eigenvector of the larger eigenvalue
   of ``G``, is at the angle ``atan2(G[0, 1] + G[1, 0], G[0, 0] - G[1, 1])/2``
   [#Oga1998]_. The d axis is the direction of the maximum inductance in a SyRM and the
   direction of the minimum inductance in a machine with PMs along the d axis. The
   saliency determines the direction modulo π, which suffices for a SyRM. For a machine
   with PMs, see `resolve_pm_polarity`.

   :param data: Samples of the tests, see `get_pulse_test_data`.
   :type data: PulseTestData
   :param pm: The machine has PMs along the d axis, defaults to False.
   :type pm: bool, optional

   :returns: Angle (rad) of the d axis in the coordinates of the tests, in the range
             [-π/2, π/2).
   :rtype: float

   .. rubric:: References

   .. [#Oga1998] Ogasawara, Akagi, "An approach to real-time position estimation at
      zero and low speed for a PM motor based on saliency," IEEE Trans. Ind. Appl.,
      1998, https://doi.org/10.1109/28.658742















   ..
       !! processed by numpydoc !!

.. py:function:: fit_converter_voltage_error(i_s, u_s, shape = None)

   
   Fit the stator resistance and the voltage error of the converter to the DC values.

   The DC voltage is modeled as the resistive voltage drop ``R_s*i_s`` plus the voltage
   error of the converter, see `ConverterVoltageError` and [#Bed2015]_. For a given
   threshold current of the current-direction function, the resistance `R_s` and the
   voltage error `u_delta` are solved by means of nonnegative least squares, and the
   threshold current giving the smallest residual is selected. The resistance includes
   the on-state resistance of the power semiconductor devices.

   The currents should span from below the threshold current, where only the sum of the
   resistance and of the slope of the voltage error is observable, to high currents,
   where the voltage error approaches `u_delta`. An error is raised if the measurements
   do not identify the threshold current, i.e., if a range of threshold currents fits
   them equally well. This is the case, e.g., if the DC voltages are proportional to
   the currents, or if the current direction is constant at all the phase currents,
   as with a saturating `shape` above the threshold current.

   :param i_s: DC stator currents (A) in stationary coordinates, see `get_dc_step_data`.
   :type i_s: ndarray
   :param u_s: DC stator voltages (V) in stationary coordinates, computed from the duty ratios
               without the compensation for the voltage error.
   :type u_s: ndarray
   :param shape: Current direction as a function of the phase current divided by the threshold
                 current, see `SmoothSign`. If not given, its default is used.
   :type shape: Callable[[ndarray], ndarray], optional

   :returns: * **R_s** (*float*) -- Stator resistance (Ω).
             * **err** (*ConverterVoltageError*) -- Voltage error of the converter.

   .. rubric:: References

   .. [#Bed2015] Bedetti, Calligaro, Petrella, "Self-commissioning of inverter
      dead-time compensation by multiple linear regression based on a physical model,"
      IEEE Trans. Ind. Appl., 2015, https://doi.org/10.1109/TIA.2015.2436882















   ..
       !! processed by numpydoc !!

.. py:function:: fit_pmsyrm_saturation_model(i_s_dq, psi_s_dq)

   
   Fit the saturation model of PM-SyRMs to current and flux linkage samples.

   All the parameters of `SaturationModelPMSyRM`, including the exponents, are fitted
   to the samples by means of nonlinear least squares. The current errors are weighted
   by ``1/(abs(i_s_dq) + 0.1*i_max)``, where `i_max` is the largest current magnitude
   of the samples. The weighting emphasizes the samples at low currents, since
   sensorless control at light load is sensitive to the errors of the model at low
   currents.

   The parameters are constrained to be nonnegative. Furthermore, the exponents are at
   most 10, and `psi_n` is at most 1.5 times the maximum magnitude of the flux linkage
   samples. These upper bounds keep the fit away from steep bridge saturation far
   outside the range of the samples. The flux linkage samples include the PM-flux
   linkage (see `get_pulse_test_data`), and the current of the fitted model is
   approximately zero at it.

   :param i_s_dq: Stator current samples (A).
   :type i_s_dq: ndarray
   :param psi_s_dq: Stator flux linkage samples (Vs).
   :type psi_s_dq: ndarray

   :returns: Fitted model.
   :rtype: SaturationModelPMSyRM















   ..
       !! processed by numpydoc !!

.. py:function:: fit_rotor_impedance(f, Z_0, order = 1)

   
   Fit the cage impedance and the leakage inductance to the rotor-branch impedances.

   The cage impedance is a resistance or a ladder circuit of the first order (see
   `CageImpedance`), whose parameters are fitted to the resistive parts of the
   rotor-branch impedances by means of least squares, nonlinear for the ladder. The
   leakage inductance is the mean of the remaining inductive parts [#Mol2021]_.

   :param f: Positive frequencies (Hz), at least three different ones for the ladder.
   :type f: ndarray
   :param Z_0: Rotor-branch impedances (Ω), see `rotor_branch_impedance`. Their resistive parts
               must be positive for the ladder and positive on average for the resistance.
   :type Z_0: ndarray
   :param order: Order of the ladder, 0 (resistance) or 1, defaults to 1.
   :type order: int, optional

   :returns: * **cage** (*CageImpedance*) -- Cage impedance.
             * **L_ell** (*float*) -- Leakage inductance (H).















   ..
       !! processed by numpydoc !!

.. py:function:: fit_saturation_model(i_s_dq, psi_s_dq, S = (4, 5, 6, 7, 8), T = (1, ), U = (1, ), V = (0, ))

   
   Fit the saturation model of SyRMs to current and flux linkage samples.

   The coefficients of `SaturationModelSyRM` are solved from all the samples by means
   of linear least squares for each candidate set of the exponents, and the set giving
   the smallest sum of the squared residuals is selected [#Hin2017]_. The coefficients
   are constrained to be nonnegative, so that the self-axis characteristics are
   monotonic.

   :param i_s_dq: Stator current samples (A).
   :type i_s_dq: ndarray
   :param psi_s_dq: Stator flux linkage samples (Vs).
   :type psi_s_dq: ndarray
   :param S: Positive candidates for the exponent of the d-axis self-saturation, defaults to
             the integers from 4 to 8. The defaults suit SyRMs, whose d axis is the
             high-inductance axis.
   :type S: Sequence[float], optional
   :param T: Positive candidates for the exponent of the q-axis self-saturation, defaults to
             1.
   :type T: Sequence[float], optional
   :param U: Candidates for the first exponent of the cross-saturation, defaults to 1.
   :type U: Sequence[float], optional
   :param V: Candidates for the second exponent of the cross-saturation, defaults to 0.
   :type V: Sequence[float], optional

   :returns: Fitted model.
   :rtype: SaturationModelSyRM















   ..
       !! processed by numpydoc !!

.. py:function:: fit_stator_inductance(i_s, psi_s, S = tuple(range(2, 13)))

   
   Fit the saturable stator inductance to the flux linkages.

   The current ``psi_s/L_s(psi_s)`` of `StatorInductance` is linear in the
   coefficients ``1/L_su`` and ``1/(L_su*c**S)`` for a given exponent `S`. The
   coefficients are solved by means of nonnegative least squares for each candidate
   exponent, and the exponent giving the smallest sum of the squared residuals is
   selected. The coefficients require flux linkages of at least two magnitudes that
   differ by more than 1% of the largest one, and the selection of the exponent
   among several candidates requires at least three.

   :param i_s: DC currents (A), i.e., magnetizing currents.
   :type i_s: ndarray
   :param psi_s: Flux linkages (Vs).
   :type psi_s: ndarray
   :param S: Positive candidates for the exponent, defaults to the integers from 2 to 12.
   :type S: Sequence[float], optional

   :returns: Fitted stator inductance.
   :rtype: StatorInductance















   ..
       !! processed by numpydoc !!

.. py:function:: fit_stator_resistance(i_s, u_s)

   
   Fit the stator resistance to the DC voltages.

   The DC voltage is modeled as ``R_s*i_s + u_0*sign(i_s)``, where the constant `u_0`
   is the voltage error of the converter. This model holds above the lowest currents.
   The resistance is the slope of the voltage, i.e., the effective stator resistance
   seen by the control system, which includes the incremental resistance of the
   converter [#Mol2021]_. The slope requires currents of at least two magnitudes that
   differ by more than 1% of the largest one.

   :param i_s: DC currents (A).
   :type i_s: ndarray
   :param u_s: DC voltages (V).
   :type u_s: ndarray

   :returns: Stator resistance (Ω).
   :rtype: float















   ..
       !! processed by numpydoc !!

.. py:function:: get_dc_step_data(ts)

   
   Compute the DC values of the current steps.

   The DC current and the DC voltage of a current step with a nonzero reference are the
   means over the second half of the step. The step must be long enough for the voltage
   to settle before its second half, e.g., about seven rotor time constants in the case
   of an induction machine, and the DC current must be within 10% of its reference. For
   each current magnitude, the results are averaged over the steps of each direction
   and then over the directions, the signs of the negative results being reversed,
   which mitigates the effect of an offset of the current measurement.

   :param ts: Time series of the control system, see `StandstillTestControlSystem`.
   :type ts: TimeSeries

   :returns: DC currents and DC voltages in the order of the current magnitudes.
   :rtype: DCStepData















   ..
       !! processed by numpydoc !!

.. py:function:: get_flux_integration_data(ts)

   
   Compute the results of the flux-integration tests.

   A flux-integration test [#Mol2021]_ is a current step from zero, i.e., from the
   beginning of the tests or from a zero-current step, to a nonzero DC current that is
   not followed by a sinusoidal step, for which it would set the DC bias. Its duration
   is ``2*tau``, where the integration time `tau` is long enough for the flux linkage
   to settle. The integral gives the change of the flux linkage, so the flux linkage
   must be zero at the start of a test. A zero-current step before a test must thus be
   long enough for the flux linkage to decay, e.g., ``2*tau``. The first step is also
   evaluated as a test, so the tests must begin with such a step unless the flux
   linkage is zero at the beginning of the tests.

   The DC voltage and the DC current are the means over the second half of the step,
   where the voltage consists of the voltage drop caused by the resistance and the
   converter. The flux linkage at the DC current is the integral of the voltage minus
   the voltage drop over the first half, the voltage drop being proportional to the
   current, with the ratio of the DC voltage to the DC current. If the current reached
   the DC current immediately, the flux linkage would equal the integral of the voltage
   over the first half minus that over the second half, which is the robust
   flux-integration test [#Ert2019]_. The voltage of each sampling period is paired
   with the mean of the currents at its ends. The DC current of each test must be
   within 10% of its reference.

   For each current magnitude, the results are averaged over the tests of each
   direction and then over the directions, the signs of the negative results being
   reversed. Since an offset of the current measurement changes the results of both
   directions equally, tests in both directions mitigate its effect.

   :param ts: Time series of the control system, see `StandstillTestControlSystem`.
   :type ts: TimeSeries

   :returns: DC currents, flux linkages, and DC voltages in the order of the current
             magnitudes.
   :rtype: FluxIntegrationData

   .. rubric:: References

   .. [#Ert2019] Erturk, Akin, "A robust method for induction motor magnetizing curve
      identification at standstill," IEEE Access, 2019,
      https://doi.org/10.1109/ACCESS.2019.2912769















   ..
       !! processed by numpydoc !!

.. py:function:: get_impedance_data(ts)

   
   Compute the stator impedances of the sinusoidal steps.

   The voltage and current phasors are computed by means of the discrete Fourier
   transform over the samples marked for it, which span an integer number of periods.
   The voltage of each sampling period is paired with the mean of the currents at its
   ends, so that both represent the same interval. The magnitude of the current phasor
   must exceed three times the RMS value of its error caused by the measurement noise,
   which is estimated from the deviations of the current from the sinusoid.

   :param ts: Time series of the control system, see `StandstillTestControlSystem`.
   :type ts: TimeSeries

   :returns: Frequencies, DC-bias currents, current amplitudes, and stator impedances.
   :rtype: ImpedanceData















   ..
       !! processed by numpydoc !!

.. py:function:: get_leakage_data(data, R_s, L_s, cage)

   
   Compute the leakage inductances of the sinusoidal steps.

   The leakage inductance of each step is solved from the rotor-branch impedance by
   subtracting the cage impedance and dividing the imaginary part by the angular
   frequency [#Mol2020]_. A step of a small amplitude gives the incremental leakage
   inductance at the DC bias, and a step of a large amplitude the equivalent inductance
   of the fundamental component at the amplitude of the rotor current. The amplitude of
   the rotor current is solved from the amplitude of the stator current by the current
   division between the stator inductance and the rotor branch.

   :param data: Results of the sinusoidal steps.
   :type data: ImpedanceData
   :param R_s: Stator resistance (Ω), see `fit_stator_resistance`.
   :type R_s: float
   :param L_s: Stator inductance, see `fit_stator_inductance`.
   :type L_s: StatorInductance
   :param cage: Cage impedance, see `fit_rotor_impedance`.
   :type cage: CageImpedance

   :returns: Rotor current amplitudes and leakage inductances.
   :rtype: LeakageData

   .. rubric:: References

   .. [#Mol2020] Mölsä, Saarakkala, Hinkkanen, Arkkio, Routimo, "A dynamic model for
      saturated induction machines with closed rotor slots and deep bars," IEEE Trans.
      Energy Convers., 2020, https://doi.org/10.1109/TEC.2019.2950810















   ..
       !! processed by numpydoc !!

.. py:function:: get_pulse_test_data(ts, R_s, psi_f = 0.0, n_p = None, J = None)

   
   Compute the current and flux linkage samples of the pulse tests.

   The flux linkage is the integral of the induced voltage from the beginning of each
   test [#Hin2017]_, where the current is zero and the flux linkage equals the PM-flux
   linkage. The induced voltage is the voltage minus the resistive voltage drop. The
   voltage is constant over each sampling period, and the current is linear between the
   samples. The voltage error of the converter should be compensated for in the tests,
   see `fit_converter_voltage_error`, which also gives the resistance.

   The integration offset of the q axis, and of the d axis if `psi_f` is zero, is
   removed such that the flux linkage is zero at the zero crossings of the current,
   since the characteristics of these axes are symmetric about the origin.

   The rotor is assumed to stay at the angle of the tests. If the inertia is given, the
   rotor angle is instead solved from the equation of motion of a free rotor without
   friction, the torque being computed from the current and the flux linkage, and the
   samples are transformed to rotor coordinates. The equation of motion is solved until
   the end of the time series, since after the tests, the current induced by the PMs of
   a rotating rotor produces torque. The rotor angle at the end of the time series can
   initialize the rotor angle estimate of the control system that takes over.

   :param ts: Time series of the control system, see `StandstillTestControlSystem`.
   :type ts: TimeSeries
   :param R_s: Stator resistance (Ω). It can be zero in tests at low currents, where the
               resistive voltage drop is negligible, e.g., in the tests for `estimate_d_axis`.
   :type R_s: float
   :param psi_f: PM-flux linkage (Vs), defaults to 0 (no PMs). It induces no voltage at
                 standstill, so it has to be known.
   :type psi_f: float, optional
   :param n_p: Number of pole pairs, needed with the inertia.
   :type n_p: int, optional
   :param J: Total moment of inertia (kgm²). If not given, the rotor is assumed to stay at
             the angle of the tests.
   :type J: float, optional

   :returns: Samples of the complete cycles of the tests.
   :rtype: PulseTestData















   ..
       !! processed by numpydoc !!

.. py:function:: plot_converter_voltage_error(data, R_s, err, base = None, err_act = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot the voltage error of the converter as a function of the DC current.

   The components of the DC voltages along the current minus the resistive voltage
   drops are plotted as points and the same component of the fitted voltage error as a
   line. This component differs from the voltage error of a phase. E.g., along an axis
   perpendicular to the axis of a phase, it approaches ``2/sqrt(3)*u_delta`` at high
   currents.

   :param data: DC values of the current steps.
   :type data: DCStepData
   :param R_s: Fitted stator resistance (Ω).
   :type R_s: float
   :param err: Fitted voltage error of the converter.
   :type err: ConverterVoltageError
   :param base: Base values for scaling. If not given, SI units are used.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param err_act: Actual voltage error of the converter, plotted for comparison if given.
   :type err_act: ConverterVoltageError, optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: plot_flux_map_comparison(flux_map, ref, base = None, latex = False)

   
   Compare a flux map with reference data.

   The d and q components of the flux map are plotted as surfaces over the current
   range of the reference data, with the constant-current loci at the currents of the
   reference data, which are shown as points. The points lie at the intersections of
   the loci if the flux map agrees with the reference data.

   :param flux_map: Flux linkage (Vs) as a function of the current (A).
   :type flux_map: Callable[[complex | ndarray], complex | ndarray]
   :param ref: Reference flux map on a rectilinear grid of the current, ascending along the
               axes.
   :type ref: MagneticModel
   :param base: Base values for scaling the maps. If not given, the maps are plotted in SI
                units.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional















   ..
       !! processed by numpydoc !!

.. py:function:: plot_leakage_inductance(leak, base = None, L_ell_act = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot the leakage inductance as a function of the rotor current amplitude.

   The equivalent leakage inductances of the sinusoidal steps, see `get_leakage_data`,
   are plotted as points.

   :param leak: Leakage inductances of the sinusoidal steps.
   :type leak: LeakageData
   :param base: Base values for scaling. If not given, SI units are used.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param L_ell_act: Actual chord leakage inductance (H), i.e., the ratio of the leakage flux linkage
                     to the rotor current, as a function of the leakage flux linkage magnitude (Vs)
                     at the DC bias. If given, it is plotted for comparison as a function of the
                     rotor current magnitude.
   :type L_ell_act: Callable[[ndarray], ndarray], optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: plot_pulse_tests(res, data, base = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot the waveforms of the pulse tests.

   The voltage references and the currents are plotted in the coordinates of the
   tests, and the flux linkages of the samples in the coordinates of `data`, which are
   rotor coordinates if the rotor movement is compensated for. The electrical rotor
   angle of the samples is compared with that of the system model, both relative to
   the coordinates of the tests. The complete cycles are shaded.

   :param res: Simulation results of the tests.
   :type res: ~motulator.common.model.SimulationResults
   :param data: Samples of the tests, see `get_pulse_test_data`.
   :type data: PulseTestData
   :param base: Base values for scaling the waveforms. If not given, the waveforms are plotted
                in SI units.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: plot_rotor_impedance(f, Z_0, cage, L_ell, base = None, cage_act = None, L_ell_act = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot the rotor-branch impedance as a function of the frequency.

   The resistive part and the inductance, i.e., the reactive part divided by the
   angular frequency, of the rotor-branch impedances computed from the tests are
   plotted as points, and those of the fitted model as lines.

   :param f: Frequencies (Hz) of the steps.
   :type f: ndarray
   :param Z_0: Rotor-branch impedances (Ω) of the steps, see `rotor_branch_impedance`.
   :type Z_0: ndarray
   :param cage: Fitted cage impedance.
   :type cage: CageImpedance
   :param L_ell: Fitted leakage inductance (H).
   :type L_ell: float
   :param base: Base values for scaling. If not given, SI units are used.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param cage_act: Actual cage impedance, plotted for comparison together with `L_ell_act`.
   :type cage_act: CageImpedance, optional
   :param L_ell_act: Actual leakage inductance (H), given together with `cage_act`.
   :type L_ell_act: float, optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: plot_single_axis_tests(res, base = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot the voltage reference and the current along the axis of the single-axis tests.

   :param res: Simulation results of the tests.
   :type res: ~motulator.common.model.SimulationResults
   :param base: Base values for scaling the waveforms. If not given, the waveforms are plotted
                in SI units.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: plot_stator_inductance(data, L_s, base = None, L_s_act = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot the flux linkage as a function of the magnetizing current.

   The results of the flux-integration tests are plotted as points and the fitted
   model as a line.

   :param data: Results of the flux-integration tests.
   :type data: FluxIntegrationData
   :param L_s: Fitted stator inductance.
   :type L_s: StatorInductance
   :param base: Base values for scaling. If not given, SI units are used.
   :type base: ~motulator.drive.utils.BaseValues, optional
   :param L_s_act: Actual stator inductance, plotted for comparison if given.
   :type L_s_act: StatorInductance, optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: resolve_pm_polarity(theta_1, theta_2, min_rotation = np.pi / 180)

   
   Resolve the direction of the PMs from the rotation of a free rotor.

   Between the two estimates of `estimate_d_axis`, the current is fed along the axis
   at ``theta_1 + pi/2`` as a positive and an equally long negative step, e.g., by
   means of `SingleAxisTestController`. The current is perpendicular to the estimated
   d axis, so the reluctance torque is zero at the start. If the d axis at `theta_1`
   points to the PMs, the PM torque turns the rotor in the positive direction,
   otherwise in the negative direction. The rotation should be small compared with
   π/2, e.g., a few degrees, but larger than the errors of the estimates.

   :param theta_1: Angle (rad) of the d axis modulo π before the rotation.
   :type theta_1: float
   :param theta_2: Angle (rad) of the d axis modulo π after the rotation.
   :type theta_2: float
   :param min_rotation: Smallest magnitude of the rotation (rad) that resolves the direction, defaults
                        to π/180.
   :type min_rotation: float, optional

   :returns: Angle (rad) of the d axis pointing to the PMs after the rotation, in the range
             [-π, π).
   :rtype: float















   ..
       !! processed by numpydoc !!

.. py:function:: rotor_branch_impedance(data, R_s, L_s)

   
   Compute the impedances of the rotor branch.

   The stator impedance is the stator resistance in series with the incremental stator
   inductance at the DC-bias flux linkage, which is in parallel with the rotor branch
   [#Mol2021]_. The rotor branch consists of the incremental leakage inductance in
   series with the cage impedance.

   :param data: Stator impedances.
   :type data: ImpedanceData
   :param R_s: Stator resistance (Ω), see `fit_stator_resistance`.
   :type R_s: float
   :param L_s: Stator inductance, see `fit_stator_inductance`.
   :type L_s: StatorInductance

   :returns: Impedances (Ω) of the rotor branch.
   :rtype: ndarray















   ..
       !! processed by numpydoc !!

