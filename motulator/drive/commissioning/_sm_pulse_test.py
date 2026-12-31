"""Bipolar voltage pulse tests for standstill identification of synchronous machines."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import ceil, copysign

from motulator.drive.commissioning._standstill_test import (
    StandstillTestController,
    StandstillTestFeedbacks,
)
from motulator.drive.control._common import References


# %%
@dataclass
class PulseTest:
    """
    Bipolar voltage pulse test.

    The voltage of each excited axis alternates between the positive and the negative
    test voltage, and it is reversed when the current of the axis exceeds its limit. A
    test exciting one axis gives its self-axis saturation characteristics, and a test
    exciting both axes gives the cross-saturation characteristics.

    Parameters
    ----------
    u_d : float, optional
        Test-voltage magnitude (V) of the d axis, defaults to 0 (not excited).
    u_q : float, optional
        Test-voltage magnitude (V) of the q axis, defaults to 0 (not excited).
    i_d_max : float, optional
        Current limit (A) of the d axis, defaults to 0.
    i_q_max : float, optional
        Current limit (A) of the q axis, defaults to 0.
    N : int, optional
        Number of complete cycles of each excited axis, defaults to 2.
    k_pre : float, optional
        Relative current limit of an initial and a final q-axis pulse in the negative
        direction, which reduce the movement of a free rotor of a machine with PMs,
        e.g., ``1/sqrt(2)`` without saturation, defaults to 0 (no such pulses). The
        final pulse is applied if the q axis is the last one to complete its cycles.

    """

    u_d: float = 0.0
    u_q: float = 0.0
    i_d_max: float = 0.0
    i_q_max: float = 0.0
    N: int = 2
    k_pre: float = 0.0

    def __post_init__(self) -> None:
        if self.u_d < 0 or self.u_q < 0 or self.u_d + self.u_q == 0:
            raise ValueError("Test voltages must be nonnegative and not both zero")
        if (self.u_d > 0 and self.i_d_max <= 0) or (self.u_q > 0 and self.i_q_max <= 0):
            raise ValueError("Current limit of an excited axis must be positive")
        if self.N < 1:
            raise ValueError("N must be a positive integer")
        if not 0 <= self.k_pre < 1:
            raise ValueError("k_pre must be in the range [0, 1)")
        if self.k_pre > 0 and self.u_q == 0:
            raise ValueError("k_pre needs the q axis to be excited")


@dataclass
class PulseTestReferences(References):
    """Reference signals of the pulse tests."""

    test: int = -1  # Index of the ongoing test, -1 after the tests
    cycles: bool = False  # Complete cycles of the test are ongoing


# %%
class _Axis:
    """Hysteresis controller of an axis, with deadbeat control to zero the current."""

    def __init__(
        self,
        u: float,
        i_max: float,
        N: int,
        k_pre: float = 0.0,
        g: float = 0.0,
        u_lim: float = 0.0,
    ) -> None:
        self.u, self.i_max, self.N, self.k_pre = u, i_max, N, k_pre
        # Voltage limit of holding the current at zero, the test voltage if excited
        self.u_lim = u if u > 0 else u_lim
        # Sign of the voltage and the number of its reversals, not counting the reversal
        # of the initial pulse
        self.s: float = -1.0 if k_pre > 0 else 1.0
        self.edges: int = -1 if k_pre > 0 else 0
        self.g: float = g  # Current change per voltage over a sampling period (A/V)
        self._i: float = 0.0  # Previous current
        # Voltage references of the previous and the ongoing sampling periods
        self._u: tuple[float, float] = (0.0, 0.0)

    def _measure(self, i: float) -> None:
        """Estimate the gain from the response to the full voltage."""
        if self.u > 0 and abs(self._u[0]) == self.u:
            self.g = (i - self._i) / self._u[0]
        self._i = i

    def _apply(self, u: float) -> float:
        """Store the voltage reference of the next sampling period."""
        self._u = (self._u[1], u)
        return u

    def pulse(self, i: float) -> float:
        """Reverse the voltage when the current exceeds its limit."""
        self._measure(i)
        if self.s * i > (self.i_max if self.edges >= 0 else self.k_pre * self.i_max):
            self.s = -self.s
            self.edges += 1
        return self._apply(self.s * self.u)

    def ramp_down(self, i: float) -> float:
        """Drive the current to zero, accounting for the ongoing sampling period."""
        self._measure(i)
        # Final pulse, if the last voltage reversal completed the cycles
        if self.k_pre > 0 and self.edges == 2 * self.N + 1:
            if self.s * i <= self.k_pre * self.i_max:
                return self._apply(self.s * self.u)
            self.edges += 1
        i_pred = i + self.g * self._u[1]  # Current at the end of the ongoing period
        u = -i_pred / self.g if self.g > 0 else -copysign(self.u, i_pred)
        return self._apply(max(min(u, self.u), -self.u))

    def hold_zero(self, i: float) -> float:
        """Hold the current at zero, or apply zero voltage if the gain is unknown."""
        i_pred = i + self.g * self._u[1]
        u = -i_pred / self.g if self.g > 0 else 0.0
        return self._apply(max(min(u, self.u_lim), -self.u_lim))

    @property
    def settled(self) -> bool:
        """The latest voltage reference is not limited, i.e., the current is zeroed."""
        return abs(self._u[1]) < self.u or self.u == 0


class PulseTestController(StandstillTestController):
    """
    Sequence of bipolar voltage pulse tests at standstill.

    This controller runs the tests of the standstill identification method [#Hin2017]_,
    see `PulseTest`, whose d and q axes are the axes of the coordinates at the angle
    `theta`. A test begins at zero current. Its complete cycles, marked by the reference
    signal `cycles`, last from the first voltage reversals of the excited axes until
    each of them has completed its cycles. Then, the currents of the excited axes are
    driven to zero, followed by a pause. The flux linkages are computed afterwards, see
    `get_pulse_test_data`.

    Parameters
    ----------
    tests : Sequence[PulseTest]
        Tests in the order they are run.
    theta : float, optional
        Angle (rad) of the coordinates of the tests in stationary coordinates, e.g.,
        the estimated electrical angle of the d axis, defaults to 0.
    t_pause : float, optional
        Duration (s) of the pause after each test, at least one sampling period,
        defaults to 0.02. In the pause, the voltage of an excited axis is zero. The
        current of an axis not excited is controlled to zero if an earlier test has
        excited the axis, otherwise its voltage is zero.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    References
    ----------
    .. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless
       self-commissioning of synchronous reluctance motors at standstill without rotor
       locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624

    """

    def __init__(
        self,
        tests: Sequence[PulseTest],
        theta: float = 0.0,
        t_pause: float = 0.02,
        T_s: float = 125e-6,
    ) -> None:
        super().__init__(theta, T_s)
        self.tests = tuple(tests)
        self.t_pause = t_pause
        self._n: int = -1  # Index of the ongoing test
        self._axes: tuple[_Axis, _Axis] = (_Axis(0.0, 0.0, 0), _Axis(0.0, 0.0, 0))
        # Gain and voltage of the latest test exciting each axis
        self._gains: list[tuple[float, float]] = [(0.0, 0.0), (0.0, 0.0)]
        self._ramp_down: bool = False
        self._pause: int = 0  # Remaining sampling periods of the pause
        self._start_next_test()

    @property
    def done(self) -> bool:
        """All the tests have been completed."""
        return self._n == len(self.tests)

    def _start_next_test(self) -> None:
        self._n += 1
        self._ramp_down = False
        if not self.done:
            test = self.tests[self._n]
            (g_d, u_d), (g_q, u_q) = self._gains
            self._axes = (
                _Axis(test.u_d, test.i_d_max, test.N, g=g_d, u_lim=u_d),
                _Axis(test.u_q, test.i_q_max, test.N, test.k_pre, g=g_q, u_lim=u_q),
            )

    def compute_output(self, fbk: StandstillTestFeedbacks) -> PulseTestReferences:
        """Compute the voltage reference and advance the sequence of the tests."""
        ref = PulseTestReferences(T_s=self.T_s)
        if self.done:
            ref.u_s = 0j
            return ref
        ref.test = self._n
        d, q = self._axes
        if self._pause > 0:
            # The current of an axis not excited is held at zero, and the voltage of
            # an excited axis is zero
            u_d = d.hold_zero(fbk.i_s.real) if d.u == 0 else 0.0
            u_q = q.hold_zero(fbk.i_s.imag) if q.u == 0 else 0.0
            ref.u_s = complex(u_d, u_q)
            self._pause -= 1
            if self._pause == 0:
                self._start_next_test()
            return ref
        if self._ramp_down:
            ref.u_s = complex(d.ramp_down(fbk.i_s.real), q.ramp_down(fbk.i_s.imag))
            if d.settled and q.settled:
                self._pause = max(ceil(self.t_pause / self.T_s), 1)
                for k, axis in enumerate(self._axes):
                    if axis.u > 0:
                        self._gains[k] = (axis.g, axis.u)
            return ref
        ref.u_s = complex(d.pulse(fbk.i_s.real), q.pulse(fbk.i_s.imag))
        edges = min(axis.edges for axis in (d, q) if axis.u > 0)
        ref.cycles = 0 < edges <= 2 * self.tests[self._n].N
        self._ramp_down = edges > 2 * self.tests[self._n].N
        return ref
