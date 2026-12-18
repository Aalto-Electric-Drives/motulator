motulator.grid.utils
====================

.. py:module:: motulator.grid.utils

.. autoapi-nested-parse::

   
   Utility functions for grid converters.
















   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.grid.utils.BaseValues
   motulator.grid.utils.NominalValues
   motulator.grid.utils.SequenceGenerator
   motulator.grid.utils.SmoothSign


Functions
---------

.. autoapisummary::

   motulator.grid.utils.plot_control_signals
   motulator.grid.utils.plot_grid_waveforms


Package Contents
----------------

.. py:class:: BaseValues

   
   Base values.

   :param u: Voltage (V, peak, line-to-neutral).
   :type u: float
   :param i: Current (A, peak).
   :type i: float
   :param w: Angular frequency (rad/s).
   :type w: float
   :param psi: Flux linkage (Vs).
   :type psi: float
   :param p: Power (W).
   :type p: float
   :param Z: Impedance (Ω).
   :type Z: float
   :param L: Inductance (H).
   :type L: float
   :param C: Capacitance (F).
   :type C: float
   :param tau: Torque (Nm), defaults to 0.
   :type tau: float, optional
   :param n_p: Number of pole pairs, defaults to 0.
   :type n_p: int, optional
   :param w_M: Mechanical angular frequency (rad/s), defaults to 0.
   :type w_M: float, optional















   ..
       !! processed by numpydoc !!

   .. py:method:: from_nominal(nom, n_p = None)
      :classmethod:


      
      Compute base values from nominal values.

      :param nom: Nominal values.
      :type nom: NominalValues
      :param n_p: Number of pole pairs. Defaults to None, in which case the mechanical base
                  values are not computed.
      :type n_p: int, optional

      :returns: Base values.
      :rtype: BaseValues

      .. rubric:: Notes

      The nominal torque is smaller than the base torque, since the base power equals
      the nominal apparent power and the power factor and efficiency are less than
      unity.















      ..
          !! processed by numpydoc !!


   .. py:method:: unity()
      :classmethod:


      
      Create base values with all values set to 1.
















      ..
          !! processed by numpydoc !!


.. py:class:: NominalValues

   
   Nominal values.

   :param U: Voltage (V, rms, line-to-line).
   :type U: float
   :param I: Current (A, rms).
   :type I: float
   :param f: Frequency (Hz).
   :type f: float
   :param P: Power (W).
   :type P: float
   :param tau: Torque (Nm), defaults to 0.
   :type tau: float, optional















   ..
       !! processed by numpydoc !!

.. py:class:: SequenceGenerator(times, values, periodic = False)

   
   Sequence generator.

   The time array must be increasing. The output values are interpolated between the
   data points.

   :param times: Time values.
   :type times: ndarray
   :param values: Output values.
   :type values: ndarray
   :param periodic: Repeat the sequence with the period ``times[-1] - times[0]``, defaults to False.
   :type periodic: bool, optional















   ..
       !! processed by numpydoc !!

.. py:class:: SmoothSign

   
   Smooth current-direction function of a converter leg.

   The direction is ``shape(i/i_th)``, where `i` is the phase current and `i_th` is the
   threshold current. By default, the phase current charges the output capacitance of
   the leg during the dead time, which reduces the effect of the dead time at low
   currents [#Bed2015]_. Then, ``shape(x)`` is ``x/2`` if ``abs(x) < 1`` and
   ``np.sign(x)*(1 - 1/(2*abs(x)))`` otherwise. The threshold current charges the
   capacitance just within the dead time, i.e., ``i_th = 2*C*u_dc/t_d``, where `C` is
   the output capacitance of one switch (the output capacitances of the two switches of
   the leg are in parallel), `u_dc` is the DC-bus voltage, and `t_d` is the dead time.
   This function can be given to `VoltageSourceConverter` and to
   `InverterNonlinearity`.

   :param i_th: Positive threshold current (A).
   :type i_th: float
   :param shape: Direction as a function of the phase current divided by `i_th`, an odd function
                 that approaches 1 at high currents, e.g., ``lambda x: 2/np.pi*np.arctan(x)``
                 [#Hin2010]_. Defaults to the function given above.
   :type shape: Callable[[ndarray], ndarray], optional

   .. rubric:: References

   .. [#Bed2015] Bedetti, Calligaro, Petrella, "Self-commissioning of inverter
      dead-time compensation by multiple linear regression based on a physical model,"
      IEEE Trans. Ind. Appl., 2015, https://doi.org/10.1109/TIA.2015.2436882

   .. [#Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
      stator-resistance adaptation for speed-sensorless induction motor drives," IEEE
      Trans. Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650















   ..
       !! processed by numpydoc !!

.. py:function:: plot_control_signals(res, base = None, t_lims = None, t_ticks = None, y_lims = None, y_ticks = None, latex = False, save_path = None, **savefig_kwargs)

   
   Plot control signals and converter voltages.

   The powers, the converter current components in the controller coordinates, and the
   voltage magnitudes are plotted. A control system is required.

   :param res: Simulation results.
   :type res: ~motulator.common.model.SimulationResults
   :param base: Base values for scaling the waveforms. If not given, the waveforms are plotted
                in SI units.
   :type base: BaseValues, optional
   :param t_lims: Time axis limits. If None, uses full time range.
   :type t_lims: tuple[float, float], optional
   :param t_ticks: Time axis tick locations.
   :type t_ticks: ArrayLike, optional
   :param y_lims: y-axis limits for each subplot.
   :type y_lims: Sequence[tuple[float, float] | None], optional
   :param y_ticks: y-axis tick locations for each subplot.
   :type y_ticks: Sequence[ArrayLike | None], optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

.. py:function:: plot_grid_waveforms(res, base = None, t_lims = None, t_ticks = None, y_lims = None, y_ticks = None, latex = False, plot_pcc_voltage = True, save_path = None, **savefig_kwargs)

   
   Plot grid waveforms and phase angles.

   The phase angles are the grid voltage angle and the angle `fbk.theta_c` of the
   coordinates of the post-processed controller signals. For the observer-based
   grid-forming controllers, these coordinates are aligned with the estimated
   quasi-static converter voltage `v_c` (or its positive-sequence component). Without a
   control system, e.g., for a diode bridge, the phase angles are not plotted.

   :param res: Simulation results.
   :type res: ~motulator.common.model.SimulationResults
   :param base: Base values for scaling the waveforms. If not given, the waveforms are plotted
                in SI units.
   :type base: BaseValues, optional
   :param t_lims: Time axis limits. If None, uses full time range.
   :type t_lims: tuple[float, float], optional
   :param t_ticks: Time axis tick locations.
   :type t_ticks: ArrayLike, optional
   :param y_lims: y-axis limits for each subplot.
   :type y_lims: Sequence[tuple[float, float] | None], optional
   :param y_ticks: y-axis tick locations for each subplot.
   :type y_ticks: Sequence[ArrayLike | None], optional
   :param latex: Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
                 installation, defaults to False.
   :type latex: bool, optional
   :param plot_pcc_voltage: If True, plot the phase voltage waveforms at the point of common coupling (PCC).
                            Otherwise, plot the grid voltage waveforms, defaults to True.
   :type plot_pcc_voltage: bool, optional
   :param save_path: Path to save the figure. If None, the figure is not saved.
   :type save_path: str | Path, optional
   :param \*\*savefig_kwargs: Additional keyword arguments passed to plt.savefig().















   ..
       !! processed by numpydoc !!

