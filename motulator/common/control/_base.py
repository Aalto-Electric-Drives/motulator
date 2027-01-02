"""Base classes for controls."""

from cmath import exp
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from math import isclose, pi
from types import SimpleNamespace
from typing import Any, Protocol

import numpy as np

from motulator.common.control._pwm import PWM
from motulator.common.utils._utils import get_value, wrap


# %%
class References(Protocol):
    """Reference signals of a control system."""

    T_s: float  # Sampling period for next control cycle


class ConverterReferences(References, Protocol):
    """Reference signals of a converter control system."""

    d_abc: Sequence[float]  # Duty ratios


class ConverterFeedbacks(Protocol):
    """Feedback signals used in the modulation."""

    w_c: float  # Angular speed of the coordinate system
    theta_c: float  # Angular position of the coordinate system
    u_dc: float  # DC-bus voltage


@dataclass
class TimeSeries:
    """
    Container for control system's discrete-time data.

    Each signal group saved by `ControlSystem.save` becomes an attribute in
    `ControlSystem.post_process`, e.g., `fbk` and `ref`.

    """

    t: np.ndarray = field(default_factory=lambda: np.array([]))
    # Populated in post_process
    fbk: Any = field(default_factory=dict)
    ref: Any = field(default_factory=dict)

    def __getattr__(self, name: str) -> SimpleNamespace:
        """Declare the other signal groups for type checkers."""
        # Only called if the attribute is not found, i.e., the group was not saved
        raise AttributeError(
            f"{type(self).__name__!r} object has no attribute {name!r}"
        )


def hold_equivalent(T_s: float, w_c: float) -> tuple[complex, complex]:
    """
    Hold-equivalent coefficients of ``d(psi)/dt = u + v - 1j*w_c*psi``.

    With `u` constant in stationary coordinates and `v` in the coordinates rotating at
    `w_c`, ``psi(k+1) = Phi*(psi(k) + T_s*u(k)) + Gamma*v(k)``. The coefficients are
    ``Phi = exp(-1j*w_c*T_s)`` and ``Gamma = (1 - Phi)/(1j*w_c)``, whose limit is `T_s`
    at ``w_c = 0``.

    """
    # Half-angle form, requiring a single sine-cosine pair
    phi = -0.5 * w_c * T_s
    exp_j_phi = exp(1j * phi)
    return exp_j_phi * exp_j_phi, T_s * float(np.sinc(phi / pi)) * exp_j_phi


def rotate_coordinates(ts: TimeSeries, theta: np.ndarray) -> None:
    """
    Transform the controller time series to the coordinates rotated by `theta`.

    The complex signals of `fbk` and `ref` are space vectors (or arrays of them) in the
    controller coordinates, except the signals in stationary coordinates, whose names
    end in `_ab`. They are transformed, and `fbk.theta_c` is updated to the angle of the
    new coordinates.

    """
    exp_j_theta = np.exp(1j * theta)
    for group in (ts.fbk, ts.ref):
        for name, x in list(vars(group).items()):
            if np.iscomplexobj(x) and not name.endswith("_ab"):
                setattr(group, name, (exp_j_theta.conj() * x.T).T)
    ts.fbk.theta_c = wrap(ts.fbk.theta_c + theta)


def pad_with_nan(samples: list[Any], n: int, x: Any) -> None:
    """
    Pad the samples of a signal with NaN in place.

    Parameters
    ----------
    samples : list[Any]
        Samples of the signal.
    n : int
        Number of samples after the padding.
    x : Any
        Sample of the same signal, which gives the shape of the added samples.

    """
    if len(samples) < n:
        shape = np.shape(x)  # A sample can also be a sequence
        nan = np.full(shape, np.nan) if shape else np.nan
        samples.extend([nan] * (n - len(samples)))


class ControlSystem[Mdl, Meas, Ref: References, Fbk]:
    """
    Base class for control systems.

    The type parameters are the types of the model, the measurements, the reference
    signals, and the feedback signals. The control loop, see `run_control_loop`, returns
    the sampling period and the command to the converter, see `get_command`. The signals
    of each step are saved and converted into time series by `post_process`.

    The gates of the converter can be blocked with `set_enable`, see
    `compute_standby_output`.

    """

    def __init__(self) -> None:
        self.t: float = 0.0  # Controller time
        self._has_run: bool = False
        self.enabled: bool = True  # Gate enable at the latest sampling instant
        self._enable: bool | Callable[[float], bool] = True
        # Time and signal history
        self._t: list[float] = []
        self._history: dict[str, dict[str, list]] = {}

    def set_enable(self, enable: bool | Callable[[float], bool]) -> None:
        """
        Set the gate enable.

        Parameters
        ----------
        enable : bool | Callable[[float], bool]
            Gate enable, constant or a function of time, evaluated at the sampling
            instants.

        """
        self._enable = enable

    def get_enable(self) -> bool:
        """Evaluate the gate enable at the controller time."""
        return bool(get_value(self._enable, self.t))

    def get_measurement(self, mdl: Mdl) -> Meas:
        """Get measurements from the model."""
        raise NotImplementedError

    def get_feedback(self, meas: Meas) -> Fbk:
        """Get the feedback signals from the measurements."""
        raise NotImplementedError

    def compute_output(self, fbk: Fbk) -> Ref:
        """Compute controller output based on feedback."""
        raise NotImplementedError

    def compute_standby_output(self, fbk: Fbk) -> Ref:
        """Compute controller output while the gates are blocked."""
        raise TypeError(f"{type(self).__name__} does not support gate blocking")

    def update(self, ref: Ref, fbk: Fbk) -> None:
        """Advance the controller time by the sampling period."""
        self.t += ref.T_s

    def start(self, t: float) -> None:
        """Start at the sampling instant `t`, or continue if already run."""
        if not self._has_run:
            self.t = t
        # The tolerance covers the rounding errors of the accumulated sampling periods
        elif abs(self.t - t) > 1e-6:
            raise ValueError(
                f"The control system has already been run until t = {self.t:.6g} s, "
                f"but it would now start at t = {t:.6g} s. Create a new one."
            )

    def save(self, t: float, **signal_groups: Any) -> None:
        """
        Save a single timestep of data.

        The signals can vary between the timesteps, e.g., if a part of the controller is
        replaced. A signal is NaN at the timesteps in which it is not given.

        """
        n = len(self._t)  # Number of the previous timesteps
        self._t.append(t)
        for name, signals in signal_groups.items():
            group = self._history.setdefault(name, {})
            for key, value in vars(signals).items():
                # An array may be updated in place, so it is copied
                x = value.copy() if isinstance(value, np.ndarray) else value
                samples = group.setdefault(key, [])
                pad_with_nan(samples, n, x)
                samples.append(x)

    def run_control_loop(self, mdl: Mdl) -> tuple[float, Any]:
        """Run the control loop with the gate enable `enabled` set by `__call__`."""
        meas = self.get_measurement(mdl)
        fbk = self.get_feedback(meas)
        if self.enabled:
            ref = self.compute_output(fbk)
        else:
            ref = self.compute_standby_output(fbk)
        self.save(self.t, ref=ref, fbk=fbk)
        self.update(ref, fbk)
        return self.get_command(ref)

    def get_command(self, ref: Ref) -> tuple[float, Any]:
        """
        Extract the sampling period and the converter command from the references.

        The modulator of the converter converts the command into the gate states, see
        `motulator.common.model.ControlledConverter`. The command of a voltage-source
        converter consists of the duty ratios.

        """
        raise NotImplementedError

    def __call__(self, mdl: Mdl, enabled: bool | None = None) -> tuple[float, Any]:
        """
        Run the control loop.

        The simulation passes the gate enable `enabled` that it has applied to the
        converter. Otherwise, the enable is evaluated with `get_enable`.

        """
        self.enabled = self.get_enable() if enabled is None else enabled
        self._has_run = True
        return self.run_control_loop(mdl)

    def post_process(self) -> TimeSeries:
        """Convert stored lists to numpy arrays."""
        ts = TimeSeries(t=np.array(self._t))
        for name, signals in self._history.items():
            for samples in signals.values():
                pad_with_nan(samples, len(self._t), samples[-1])
            group = {k: np.array(v) for k, v in signals.items()}
            setattr(ts, name, SimpleNamespace(**group))
        return ts

    def clear_data(self) -> None:
        """Clear all stored data."""
        self._t.clear()
        self._history.clear()


# %%
class InnerController(Protocol):
    """Interface of the inner controllers."""

    @property
    def k_comp(self) -> float:
        """Angle-advance factor, see :class:`ConverterControlSystem`."""
        ...

    def update(self, ref: Any, fbk: Any) -> None:
        """Update the controller states."""
        ...

    def post_process(self, ts: TimeSeries) -> None:
        """
        Post-process the controller time series.

        If the signals are transformed to other coordinates, `fbk.theta_c` is updated to
        the angle of these coordinates. The angular speed `fbk.w_c` is not updated,
        i.e., it remains that of the controller coordinates, which equals that of the
        new coordinates in steady state.

        """
        ...


class ControlLaw(Protocol):
    """
    Interface of the control laws of the vector controllers.

    The control laws are, e.g., current controllers and flux and torque controllers.
    They get the reference signals `ref` from the reference generator and the feedback
    signals `fbk` from the observer. The sampling period is `ref.T_s`. The realized
    voltage, e.g., for the anti-windup, is `fbk.u_s` in drives and `fbk.u_c` in grid
    converters, set by the control system. At every sampling instant, `compute_output`
    is called before the modulation and `update` after it. A control law may have
    states, so every controller needs its own. A control law designed for a sampling
    period has it as the attribute `T_s`, which must equal that of the controller.

    """

    @property
    def k_comp(self) -> float:
        """Angle-advance factor, see :class:`ConverterControlSystem`."""
        ...

    def compute_output(self, ref: Any, fbk: Any) -> complex:
        """Compute the voltage reference (V) in the controller coordinates."""
        ...

    def update(self, ref: Any, fbk: Any) -> None:
        """Update the states."""
        ...


def check_sampling_period(T_s: float, *parts: object) -> None:
    """Check that the parts designed for a sampling period have the period `T_s`."""
    for part in parts:
        T_s_part = getattr(part, "T_s", T_s)
        if not isclose(T_s_part, T_s):
            raise ValueError(
                f"The sampling period of {type(part).__name__} is {T_s_part} s, but "
                f"that of the controller is {T_s} s"
            )


class ConverterControlSystem[C: InnerController](ControlSystem):
    """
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

    Parameters
    ----------
    inner_ctrl : InnerController
        Inner controller.
    pwm : PWM
        Pulse-width modulator.

    References
    ----------
    .. [#Bae2003] Bae, Sul, "A compensation method for time delay of full-digital
       synchronous frame current regulator of PWM AC drives," IEEE Trans. Ind. Appl.,
       2003, https://doi.org/10.1109/TIA.2003.810660

    """

    def __init__(self, inner_ctrl: C, pwm: PWM) -> None:
        super().__init__()
        self.inner_ctrl = inner_ctrl
        self.pwm = pwm

    def _get_ref(
        self, ref: float | Callable[[float], float] | None, quantity: str
    ) -> float:
        """Evaluate the external reference of `quantity` at the controller time."""
        if ref is None:
            raise ValueError(f"{quantity} reference must be set")
        return get_value(ref, self.t)

    def modulate(
        self, T_s: float, u_ref: complex, fbk: ConverterFeedbacks
    ) -> Sequence[float]:
        """
        Compute the duty ratios from the voltage reference.

        The reference is in the controller coordinates. Its angle is advanced by
        `k_comp*T_s*w_c`.

        """
        u_ab_ref = exp(1j * fbk.theta_c) * u_ref
        u_ab_ref *= exp(1j * self.inner_ctrl.k_comp * T_s * fbk.w_c)
        return self.pwm(T_s, u_ab_ref, fbk.u_dc, fbk.w_c)

    def update(self, ref: Any, fbk: Any) -> None:
        """Update the controller states."""
        super().update(ref, fbk)
        self.inner_ctrl.update(ref, fbk)

    def get_command(self, ref: ConverterReferences) -> tuple[float, Sequence[float]]:
        """
        Extract the sampling period and the duty ratios from the references.

        NaN duty ratios, e.g., due to a reference that is not given, stop the
        simulation.

        """
        if np.isnan(ref.d_abc).any():
            raise FloatingPointError("the duty ratios are NaN")
        return ref.T_s, ref.d_abc

    def post_process(self) -> TimeSeries:
        """Convert the stored signals to time series and post-process them."""
        ts = super().post_process()
        if self._t:
            self.inner_ctrl.post_process(ts)
        return ts
