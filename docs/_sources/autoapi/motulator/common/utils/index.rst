motulator.common.utils
======================

.. py:module:: motulator.common.utils

.. autoapi-nested-parse::

   
   Common utilities.
















   ..
       !! processed by numpydoc !!


Classes
-------

.. autoapisummary::

   motulator.common.utils.BaseValues
   motulator.common.utils.NominalValues
   motulator.common.utils.SequenceGenerator
   motulator.common.utils.SmoothSign


Functions
---------

.. autoapisummary::

   motulator.common.utils.abc2complex
   motulator.common.utils.clip
   motulator.common.utils.complex2abc
   motulator.common.utils.complex2line
   motulator.common.utils.get_value
   motulator.common.utils.harmonics
   motulator.common.utils.line2complex
   motulator.common.utils.set_style
   motulator.common.utils.wrap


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

.. py:function:: abc2complex(u)

   
   Transform three-phase quantities to a complex space vector.

   :param u: Phase quantities.
   :type u: array_like, shape (3,)

   :returns: Complex space vector (peak-value scaling).
   :rtype: complex

   .. rubric:: Examples

   >>> from motulator.common.utils import abc2complex
   >>> y = abc2complex([1, 2, 3])
   >>> y
   (-1-0.5773502691896258j)















   ..
       !! processed by numpydoc !!

.. py:function:: clip(value, min_value, max_value)

   
   Limit a value to a range.

   :param value: Value.
   :type value: float
   :param min_value: Lower limit.
   :type min_value: float
   :param max_value: Upper limit.
   :type max_value: float

   :returns: Limited value.
   :rtype: float















   ..
       !! processed by numpydoc !!

.. py:function:: complex2abc(u)

   
   Transform a complex space vector to three-phase quantities.

   :param u: Complex space vector (peak-value scaling).
   :type u: complex

   :returns: Phase quantities.
   :rtype: ndarray, shape (3,)

   .. rubric:: Examples

   >>> from motulator.common.utils import complex2abc
   >>> y = complex2abc(1-.5j)
   >>> y
   array([ 1.       , -0.9330127, -0.0669873])















   ..
       !! processed by numpydoc !!

.. py:function:: complex2line(u)

   
   Transform a complex space vector to two line-to-line quantities.

   :param u: Complex space vector (peak-value scaling).
   :type u: complex

   :returns: Line-to-line quantities `u_ab` and `u_bc`.
   :rtype: ndarray, shape (2,)

   .. rubric:: Examples

   >>> from motulator.common.utils import complex2line
   >>> y = complex2line(1-.5j)
   >>> y
   array([ 1.9330127, -0.8660254])















   ..
       !! processed by numpydoc !!

.. py:function:: get_value(u, x)

   
   Evaluate a quantity given either as a value or as a function.

   :param u: Value or function, e.g., a load torque as a function of time.
   :type u: Any | Callable[[Any], Any]
   :param x: Argument of the function.
   :type x: Any

   :returns: `u(x)` if `u` is callable, otherwise `u`.
   :rtype: Any















   ..
       !! processed by numpydoc !!

.. py:function:: harmonics(t, x, f, n)

   
   Compute the mean and the harmonics of a signal over its last period.

   The Fourier coefficient of the order `n` is the mean of `x*exp(-2j*pi*n*f*t)` over
   the last period `1/f`, the signal `x` being interpolated linearly between its
   samples, which can be unevenly spaced. The order 0 gives the mean of the signal.
   For a real signal, the amplitude of the harmonic `n > 0` is twice the magnitude of
   the coefficient. For a space vector, the coefficient is the complex amplitude of
   the component rotating at the angular speed `2*pi*n*f`.

   :param t: Time instants (s) in ascending order.
   :type t: ndarray, shape (N,)
   :param x: Signal.
   :type x: ndarray, shape (N,)
   :param f: Fundamental frequency (Hz), positive.
   :type f: float
   :param n: Orders of the harmonics.
   :type n: int | array_like

   :returns: Fourier coefficients of the given orders.
   :rtype: float | complex | ndarray

   .. rubric:: Examples

   >>> import numpy as np
   >>> from motulator.common.utils import harmonics
   >>> t = np.linspace(0, 0.03, 3001)
   >>> x = 1 + 4 * np.cos(2 * np.pi * 50 * t)
   >>> np.abs(harmonics(t, x, 50, [0, 1, 2])).round(3)
   array([1., 2., 0.])















   ..
       !! processed by numpydoc !!

.. py:function:: line2complex(u)

   
   Transform two line-to-line quantities to a complex space vector.

   :param u: Line-to-line quantities `u_ab` and `u_bc`, e.g., measured voltages.
   :type u: array_like, shape (2,)

   :returns: Complex space vector (peak-value scaling), without the zero sequence.
   :rtype: complex

   .. rubric:: Examples

   >>> from motulator.common.utils import line2complex
   >>> y = line2complex([2, -1])
   >>> y
   (1-0.5773502691896258j)















   ..
       !! processed by numpydoc !!

.. py:function:: set_style(latex = False)

   
   Configure matplotlib for screen viewing or for LaTeX documents.

   The plotting functions of motulator create their figures in the style for screen
   viewing, or in the style for LaTeX documents after it has been set with this
   function. The style can also be set before drawing other figures (e.g., in related
   packages).

   :param latex: Use the style for LaTeX documents instead of the style for screen viewing,
                 defaults to False. This style requires a working LaTeX installation.
   :type latex: bool, optional















   ..
       !! processed by numpydoc !!

.. py:function:: wrap(theta)

   
   Wrap an angle into the range [-pi, pi).

   :param theta: Angle (rad).
   :type theta: float | ndarray

   :returns: Wrapped angle (rad).
   :rtype: float | ndarray















   ..
       !! processed by numpydoc !!

