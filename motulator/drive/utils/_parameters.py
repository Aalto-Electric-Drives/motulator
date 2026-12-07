"""Common dataclasses usable in models and control of machine drives."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Any, NamedTuple, Protocol, cast

import numpy as np
from scipy.optimize import brentq, root, root_scalar

from motulator.common.utils._utils import get_value

# Step (A) of the finite differences of the currents in the synchronous machine maps
H_I: float = 1e-3
# Step (Vs) of the finite differences of the flux linkages in the induction machine maps
H_PSI: float = 1e-6
# PM-flux linkage (Vs) below which a synchronous machine has no permanent magnets, e.g.,
# for a map fitted to data with a small offset at zero current
PSI_F_MIN: float = 1e-3
# Read-only identity matrix for the partial derivatives of the hybrid maps
_EYE: np.ndarray = np.eye(2)
_EYE.flags.writeable = False


# %%
def _solve_pm_flux(i_d: Callable[[float], float]) -> float:
    """
    Solve the PM-flux linkage from i_d(psi_f) = 0.

    The root is bracketed by doubling the upper bound, starting from 1 mVs, and found by
    Brent's method.

    """
    i_lo = i_d(0.0)
    if i_lo >= 0:  # No permanent magnets
        return 0.0
    psi_lo, psi_hi = 0.0, 1e-3
    while (i_hi := i_d(psi_hi)) < 0 and psi_hi < 1e3:
        psi_lo, psi_hi = psi_hi, 2 * psi_hi
    # Accept only a converged root within a finite bracket, e.g., not NaN values outside
    # the domain of the map
    if np.isfinite(i_lo) and i_hi >= 0:
        sol = root_scalar(i_d, bracket=(psi_lo, psi_hi), method="brentq")
        if sol.converged:
            return sol.root
    raise ValueError("The PM-flux linkage cannot be solved from the current map")


# %%
# The 2x2 matrix helpers compute with Python floats, which are faster than NumPy
# scalars in the scalar arithmetic of the controllers
def mat_vec(M: np.ndarray, x: complex) -> complex:
    """Product ``M @ x`` of a real 2x2 matrix and a complex number as a vector."""
    (a, b), (c, d) = M.tolist()
    return complex(a * x.real + b * x.imag, c * x.real + d * x.imag)


def perpendicular(M: np.ndarray, x: complex) -> float:
    """Component of ``M @ u`` along `u`, where `u` is the unit vector perpendicular to
    `x` and `M` is a real 2x2 matrix."""
    (a, b), (c, d) = M.tolist()
    if x == 0:
        return d
    # Quadratic form of M with the unit vector (-x.imag, x.real)/abs(x)
    return (a * x.imag**2 - (b + c) * x.real * x.imag + d * x.real**2) / abs(x) ** 2


def mat_solve(M: np.ndarray, x: complex) -> complex:
    """Solution ``y`` of ``M @ y = x`` for a real 2x2 matrix and a complex number."""
    (a, b), (c, d) = M.tolist()
    det = a * d - b * c
    return complex(d * x.real - b * x.imag, a * x.imag - c * x.real) / det


def aux_flux(i_s: complex, psi_s: complex, L_s: np.ndarray) -> complex:
    """Auxiliary flux linkage of a synchronous machine in rotor coordinates."""
    return (
        psi_s
        - L_s[1, 1] * i_s.real
        - 1j * L_s[0, 0] * i_s.imag
        + 1j * L_s[0, 1] * i_s.conjugate()
    )


def aux_current(psi_s: complex, i_s: complex, L_s: np.ndarray) -> complex:
    """Auxiliary current of a synchronous machine in the coordinates of the arguments,
    with the incremental inductance matrix `L_s`."""
    (a, b), (_, d) = L_s.tolist()
    return mat_vec(L_s, psi_s) / (a * d - b**2) - i_s


# %%
def _torque(i_s: Any, psi_s: Any) -> Any:
    """Electromagnetic torque per pole pair, without spatial harmonics."""
    return 1.5 * (i_s * psi_s.conjugate()).imag


# %%
class BaseSynchronousMachinePars(Protocol):
    """
    Base class for synchronous machine parameters, as used by the machine model.

    The machine model consists of the stator resistance and the magnetic model, which
    maps the stator flux linkage to the stator current. The permanent-magnet flux
    linkage `psi_f` is the stator flux linkage at zero current.

    """

    n_p: int
    R_s: float
    G_c: float
    psi_f: float

    def magnetic_map(
        self, psi_s_dq: complex | np.ndarray, exp_j_theta_m: complex | np.ndarray
    ) -> tuple[complex | np.ndarray, float | np.ndarray]:
        """
        Magnetic map as a function of flux linkage and electrical rotor angle.

        Parameters
        ----------
        psi_s_dq : complex | ndarray
            Stator flux linkage (Vs) in rotor coordinates.
        exp_j_theta_m : complex | ndarray
            Complex exponential of the electrical rotor angle.

        Returns
        -------
        tuple[complex | ndarray, float | ndarray]
            Stator current (A) in rotor coordinates and electromagnetic torque (Nm) per
            pole pair.

        """
        ...


# %%
class BaseSynchronousMachineControlPars(Protocol):
    """
    Base class for synchronous machine parameters, as used by the control systems.

    The control systems use the flux map of the machine in rotor coordinates.

    """

    n_p: int
    R_s: float
    psi_f: float

    def psi_s_dq(self, i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        """Flux linkage (Vs) as a function of the stator current (A)."""
        ...

    def incr_ind_mat(self, i_s_dq: complex | np.ndarray) -> np.ndarray:
        """Incremental inductance matrix (H) as a function of the stator current (A)."""
        ...

    def iterate_i_s_dq(self, psi_s_dq: complex) -> complex:
        """Stator current (A) as a function of the flux linkage (Vs)."""
        ...


# %%
@dataclass
class SynchronousMachinePars(
    BaseSynchronousMachinePars, BaseSynchronousMachineControlPars
):
    """
    Synchronous machine parameters, without saturation.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    L_d : float
        d-axis inductance (H).
    L_q : float
        q-axis inductance (H).
    psi_f : float
        Permanent-magnet flux linkage (Vs).
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    """

    n_p: int
    R_s: float
    L_d: float
    L_q: float
    psi_f: float
    G_c: float = 0.0

    def i_s_dq(self, psi_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        """Current (A) as a function of the flux linkage (Vs)."""
        i_d = (np.real(psi_s_dq) - self.psi_f) / self.L_d
        i_q = np.imag(psi_s_dq) / self.L_q
        i_s_dq = i_d + 1j * i_q
        return i_s_dq

    def psi_s_dq(self, i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        """Flux linkage (Vs) as a function of the stator current (A)."""
        psi_d = self.L_d * np.real(i_s_dq) + self.psi_f
        psi_q = self.L_q * np.imag(i_s_dq)
        psi_s_dq = psi_d + 1j * psi_q
        return psi_s_dq

    def incr_ind_mat(self, i_s_dq: complex | np.ndarray) -> np.ndarray:
        """Incremental inductance matrix (H)."""
        return np.array([[self.L_d, 0], [0, self.L_q]])

    def iterate_i_s_dq(self, psi_s_dq: complex) -> complex:
        """Compute the current from the flux linkage in closed form."""
        return complex(self.i_s_dq(psi_s_dq))

    def magnetic_map(
        self, psi_s_dq: complex | np.ndarray, exp_j_theta_m: complex | np.ndarray
    ) -> tuple[complex | np.ndarray, float | np.ndarray]:
        """Magnetic map."""
        i_s_dq = self.i_s_dq(psi_s_dq)
        return i_s_dq, _torque(i_s_dq, psi_s_dq)


# %%
@dataclass
class SaturatedSynchronousMachinePars(
    BaseSynchronousMachinePars, BaseSynchronousMachineControlPars
):
    """
    Parameters of a saturated synchronous machine.

    The magnetic model is given as a current map (current as a function of the flux
    linkage), as a flux map (flux linkage as a function of the current), or as both. The
    machine model uses the current map, and the control methods use the flux map. The
    class also provides the incremental inductance matrix, which can be used in control
    and optimal reference generation.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    i_s_dq_fcn : Callable[[complex], complex], optional
        Stator current (A) as a function of the stator flux linkage (Vs), needed in the
        machine model.
    psi_s_dq_fcn : Callable[[complex], complex], optional
        Stator flux linkage (Vs) as a function of the stator current (A), needed in the
        control methods and for the control loci. It should be differentiable if
        incremental inductances are used.
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    Notes
    -----
    The magnetic model is lossless if the current is the gradient of `W` with respect to
    the real and imaginary parts of the flux linkage, where `W` is the field energy
    multiplied by 2/3. The current map then fulfills the reciprocity condition
    ``di_d/dpsi_q = di_q/dpsi_d``. Similarly, the flux map is the gradient of the
    co-energy with respect to the real and imaginary parts of the current. These
    conditions are not checked. The maps in `motulator.drive.gradnet` fulfill them.

    The PM-flux linkage `psi_f` is the d-axis flux linkage at zero current, computed
    from the map. A value below 1 mVs is set to zero, and the control methods then
    treat the machine as one without permanent magnets.

    """

    n_p: int
    R_s: float
    i_s_dq_fcn: Callable[[complex | np.ndarray], complex | np.ndarray] | None = None
    psi_s_dq_fcn: Callable[[complex | np.ndarray], complex | np.ndarray] | None = None
    G_c: float = 0.0
    psi_f: float = field(init=False, default=0.0)

    def __post_init__(self) -> None:
        if self.i_s_dq_fcn is not None:
            self.psi_f = _solve_pm_flux(
                lambda psi_d: float(np.real(self.i_s_dq(psi_d)))
            )
        elif self.psi_s_dq_fcn is not None:
            self.psi_f = complex(self.psi_s_dq_fcn(0j)).real
        else:
            raise ValueError("Either i_s_dq_fcn or psi_s_dq_fcn must be provided")
        if self.psi_f < PSI_F_MIN:  # No permanent magnets
            self.psi_f = 0.0

    def i_s_dq(self, psi_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        """Current (A) as a function of the flux linkage (Vs)."""
        if self.i_s_dq_fcn is not None:
            return self.i_s_dq_fcn(psi_s_dq)
        else:
            raise ValueError("i_s_dq_fcn must be provided")

    def psi_s_dq(self, i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        """Flux linkage (Vs) as a function of the stator current (A)."""
        if self.psi_s_dq_fcn is not None:
            return self.psi_s_dq_fcn(i_s_dq)
        else:
            raise ValueError("psi_s_dq_fcn must be provided")

    def incr_ind_mat(self, i_s_dq: complex | np.ndarray) -> np.ndarray:
        """Incremental inductance matrix (H)."""
        # Use the Jacobian of the flux map, if available (e.g., GradNet flux maps)
        if (jacobian := getattr(self.psi_s_dq_fcn, "jacobian", None)) is not None:
            return np.moveaxis(jacobian(i_s_dq), (-2, -1), (0, 1))
        pts = np.array(
            [i_s_dq + H_I, i_s_dq - H_I, i_s_dq + 1j * H_I, i_s_dq - 1j * H_I]
        )
        psi = cast(np.ndarray, self.psi_s_dq(pts))
        psi_dev_d = psi[0] - psi[1]
        psi_dev_q = psi[2] - psi[3]
        L_dd = np.real(psi_dev_d) / (2 * H_I)
        L_qq = np.imag(psi_dev_q) / (2 * H_I)
        L_dq = np.real(psi_dev_q) / (2 * H_I)
        return np.array([[L_dd, L_dq], [L_dq, L_qq]])

    def iterate_i_s_dq(self, psi_s_dq: complex) -> complex:
        """
        Compute the current from the flux linkage.

        The current map is used if available. Otherwise, the current is computed
        iteratively from the flux map using a root-finding algorithm, which is less
        efficient but may be convenient in some special cases.

        """
        if self.i_s_dq_fcn is not None:
            return complex(self.i_s_dq(psi_s_dq))

        def error(x: list[float]) -> list[float]:
            i_s = x[0] + 1j * x[1]
            err = complex(self.psi_s_dq(i_s)) - psi_s_dq
            return [err.real, err.imag]

        def jac(x: list[float]) -> np.ndarray:
            return self.incr_ind_mat(x[0] + 1j * x[1])

        # Initial guess from the incremental inductances at zero current
        L = self.incr_ind_mat(0j)
        i_s0 = (psi_s_dq.real - self.psi_f) / L[0, 0] + 1j * psi_s_dq.imag / L[1, 1]
        sol = root(error, [i_s0.real, i_s0.imag], jac=jac, method="hybr")
        # The residual is checked instead of sol.success, since the solver reports no
        # progress at the rounding error, e.g., of single-precision maps. A NaN
        # residual, e.g., outside the domain of the map, fails the check.
        if not np.hypot(*sol.fun) <= 1e-5 * max(abs(psi_s_dq), 0.1):
            raise ValueError(f"Flux linkage {psi_s_dq} not invertible: {sol.message}")
        return sol.x[0] + 1j * sol.x[1]

    def magnetic_map(
        self, psi_s_dq: complex | np.ndarray, exp_j_theta_m: complex | np.ndarray
    ) -> tuple[complex | np.ndarray, float | np.ndarray]:
        """Magnetic map."""
        i_s_dq = self.i_s_dq(psi_s_dq)
        return i_s_dq, _torque(i_s_dq, psi_s_dq)


# %%
@dataclass
class SpatialSaturatedSynchronousMachinePars(BaseSynchronousMachinePars):
    """
    Parameters of a saturated synchronous machine with spatial harmonics.

    The magnetic model contains spatial harmonics in addition to the saturation effects.
    The class parametrizes the machine model only, since the control methods do not
    support spatial harmonics.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    magnetic_map_fcn : Callable[[complex, complex], tuple[complex, float]]
        Stator current (A) and electromagnetic torque (Nm) per pole pair as functions of
        the stator flux linkage (Vs) and the complex exponential of the electrical rotor
        angle.
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    Notes
    -----
    The magnetic model is lossless if the current is the gradient of `W` with respect to
    the real and imaginary parts of the flux linkage and the torque per pole pair is::

        tau_m = 3/2*(imag(i_s*conj(psi_s)) - dW/dtheta_m)

    where `W` is the field energy multiplied by 2/3, as a function of the flux linkage
    and the electrical rotor angle `theta_m`. These conditions are not checked. The maps
    with harmonics in `motulator.drive.gradnet` fulfill them.

    """

    n_p: int
    R_s: float
    magnetic_map_fcn: Callable[
        [complex | np.ndarray, complex | np.ndarray],
        tuple[complex | np.ndarray, float | np.ndarray],
    ]
    G_c: float = 0.0
    psi_f: float = field(init=False, default=0.0)

    def __post_init__(self) -> None:
        self.psi_f = _solve_pm_flux(
            lambda psi_d: float(np.real(self.magnetic_map_fcn(psi_d, 1.0)[0]))
        )
        if self.psi_f < PSI_F_MIN:  # No permanent magnets
            self.psi_f = 0.0

    def magnetic_map(
        self, psi_s_dq: complex | np.ndarray, exp_j_theta_m: complex | np.ndarray
    ) -> tuple[complex | np.ndarray, float | np.ndarray]:
        """Magnetic map."""
        return self.magnetic_map_fcn(psi_s_dq, exp_j_theta_m)


# %%
class CageImpedance:
    """
    Impedance of the rotor cage as a ladder circuit.

    The impedance of the cage in rotor coordinates is::

        Z(s) = R[0] + 1/(1/(s*L[0]) + 1/(R[1] + 1/(1/(s*L[1]) + ...)))

    i.e., a ladder of series resistances and shunt inductances, terminated with the last
    resistance [#Mol2020]_. Hence, ``R[0]`` is the DC resistance and ``L[0]`` is the DC
    inductance of the cage. The ladder models the deep-bar effect, i.e., the rotor
    resistance increasing and the rotor leakage inductance decreasing with the frequency
    of the rotor current. Without inductances, the impedance is the resistance ``R[0]``.
    The flux linkages of the inductances are the states.

    Parameters
    ----------
    R : Sequence[float]
        Series resistances (Ω), one more than the inductances. The first one is
        nonnegative and the others are positive.
    L : Sequence[float], optional
        Shunt inductances (H), positive, defaults to no inductances.

    References
    ----------
    .. [#Mol2020] Mölsä, Saarakkala, Hinkkanen, Arkkio, Routimo, "A dynamic model for
       saturated induction machines with closed rotor slots and deep bars," IEEE Trans.
       Energy Convers., 2020, https://doi.org/10.1109/TEC.2019.2950810

    """

    def __init__(
        self, R: Sequence[float] | np.ndarray, L: Sequence[float] | np.ndarray = ()
    ) -> None:
        self.R = np.array(R, dtype=float)
        self.L = np.array(L, dtype=float)
        if self.R.ndim != 1 or self.L.ndim != 1 or self.R.size != self.L.size + 1:
            raise ValueError("R must have one more element than L")
        R = self.R
        if not (np.isfinite(R).all() and R[0] >= 0 and (R[1:] > 0).all()):
            raise ValueError("R must be finite, R[0] nonnegative, and R[1:] positive")
        if not (np.isfinite(self.L).all() and (self.L > 0).all()):
            raise ValueError("L must be finite and positive")

    @classmethod
    def from_rectangular_bars(cls, R_0: float, L_0: float, N: int) -> "CageImpedance":
        """
        Ladder of rectangular rotor bars.

        The elements are ``R[n] = (4*n + 1)*R_0`` and ``L[n] = 3*L_0/(4*n + 3)``
        [#Mol2020]_. The impedance of the end rings is omitted.

        Parameters
        ----------
        R_0 : float
            DC resistance (Ω).
        L_0 : float
            DC inductance (H).
        N : int
            Number of the inductances, i.e., the order of the ladder.

        Returns
        -------
        CageImpedance
            Ladder of the order `N`.

        """
        n = np.arange(N + 1)
        return cls(R=(4 * n + 1) * R_0, L=3 * L_0 / (4 * n[:N] + 3))

    def Z(self, s: complex | np.ndarray) -> complex | np.ndarray:
        """
        Impedance.

        Parameters
        ----------
        s : complex | ndarray
            Complex frequency (rad/s).

        Returns
        -------
        complex | ndarray
            Impedance (Ω).

        """
        Z = self.R[-1] + 0 * s
        for R_n, L_n in zip(self.R[-2::-1], self.L[::-1], strict=True):
            Z = R_n + s * L_n * Z / (s * L_n + Z)
        return Z

    def foster_form(self) -> tuple[np.ndarray, np.ndarray]:
        """
        Branches of the equivalent Foster circuit.

        The impedance is equivalently::

            Z(s) = R[0] + sum(s*L_f*R_f/(R_f + s*L_f))

        i.e., the DC resistance in series with the parallel connections of the
        resistances `R_f` and the inductances `L_f`, one branch for each inductance of
        the ladder. A branch whose elements round to zero is left out. The inductances
        `L_f` sum up to the DC inductance ``L[0]``.

        Returns
        -------
        R_f : ndarray
            Resistances (Ω) of the branches.
        L_f : ndarray
            Inductances (H) of the branches.

        """
        # The ladder states psi_c of `rhs` follow d(psi_c)/dt = -B @ (psi_c/L) + b*i_r,
        # where B = M.T @ M and b = B[:, 0] with M = sqrt(R[1:, None])*T, T being the
        # lower triangular matrix of ones. The branches are the modes of this system.
        # The singular values of M/sqrt(L) give their inverse time constants and the
        # right singular vectors their shares of L[0], both as squares, so that an
        # ill-conditioned ladder cannot give negative branches.
        N = self.L.size
        if not N:
            return np.zeros(0), np.zeros(0)
        M = np.sqrt(self.R[1:, None]) * np.tril(np.ones((N, N))) / np.sqrt(self.L)
        _, s, Vh = np.linalg.svd(M)
        L_f = self.L[0] * Vh[:, 0] ** 2
        R_f = s**2 * L_f
        return R_f[R_f > 0], L_f[R_f > 0]

    def rhs(
        self, psi_c: np.ndarray, i_r: complex
    ) -> tuple[complex, Sequence[complex] | np.ndarray]:
        """
        Compute the voltage and the state derivatives.

        Parameters
        ----------
        psi_c : ndarray
            Flux linkages (Vs) of the inductances.
        i_r : complex
            Rotor current (A).

        Returns
        -------
        tuple[complex, Sequence[complex] | ndarray]
            Voltage (V) across the impedance and time derivatives of `psi_c`.

        """
        R, L = self.R, self.L
        if not L.size:
            return float(R[0]) * i_r, ()
        # Currents of the resistances R[1], R[2], ..., and the voltages across the
        # inductances, each being the sum of the resistive voltages behind it
        i = i_r - np.cumsum(psi_c / L)
        d_psi_c = np.cumsum((R[1:] * i)[::-1])[::-1]
        return R[0] * i_r + d_psi_c[0], d_psi_c


# %%
class BaseInductionMachinePars(Protocol):
    """
    Base class for induction machine parameters, as used by the machine model.

    The machine model consists of the stator resistance, the magnetic model, and the
    rotor cage. The magnetic model maps the stator and rotor flux linkages to the stator
    and rotor currents. The rotor quantities can be scaled freely, e.g., as in the Γ
    model or in the inverse-Γ model, provided that the magnetic map and the cage
    impedance use the same scaling.

    """

    n_p: int
    R_s: float
    G_c: float

    @property
    def cage(self) -> CageImpedance:
        """Impedance of the rotor cage, which the machine model reads when created."""
        ...

    def magnetic_map(
        self,
        psi_s_dq: complex | np.ndarray,
        psi_r_dq: complex | np.ndarray,
        exp_j_theta_m: complex | np.ndarray,
    ) -> tuple[complex | np.ndarray, complex | np.ndarray, float | np.ndarray]:
        """
        Magnetic map as a function of flux linkages and electrical rotor angle.

        Parameters
        ----------
        psi_s_dq : complex | ndarray
            Stator flux linkage (Vs) in rotor coordinates.
        psi_r_dq : complex | ndarray
            Rotor flux linkage (Vs) in rotor coordinates.
        exp_j_theta_m : complex | ndarray
            Complex exponential of the electrical rotor angle.

        Returns
        -------
        tuple[complex | ndarray, complex | ndarray, float | ndarray]
            Stator current (A) and rotor current (A) in rotor coordinates, both positive
            into the windings, and electromagnetic torque (Nm) per pole pair.

        """
        ...


def _cage_impedance(R_r: float | CageImpedance) -> CageImpedance:
    """Cage impedance given as a resistance or as an impedance."""
    return R_r if isinstance(R_r, CageImpedance) else CageImpedance([R_r])


# %%
class HybridMapLinearization(NamedTuple):
    """
    Hybrid map and its partial derivatives at an operating point.

    The matrices act on the real and imaginary parts of the space vectors. For a
    lossless magnetic model, `L_t` and `G_r` are symmetric, and the partial derivative
    of the rotor current with respect to the stator current is ``-S.T``.

    Parameters
    ----------
    psi_s : complex
        Stator flux linkage (Vs).
    i_r : complex
        Rotor current (A).
    L_t : ndarray, shape (2, 2)
        Incremental transient inductance matrix (H), i.e., the partial derivative of the
        stator flux linkage with respect to the stator current.
    S : ndarray, shape (2, 2)
        Partial derivative of the stator flux linkage with respect to the rotor flux
        linkage.
    G_r : ndarray, shape (2, 2)
        Partial derivative (1/H) of the rotor current with respect to the rotor flux
        linkage.

    """

    psi_s: complex
    i_r: complex
    L_t: np.ndarray
    S: np.ndarray
    G_r: np.ndarray


class BaseInductionMachineControlPars(Protocol):
    """
    Base class for induction machine parameters, as used by the control systems.

    The control systems use the stator resistance, the rotor cage, and the hybrid map of
    the magnetic model, which gives the stator flux linkage and the rotor current as
    functions of the stator current and the rotor flux linkage. The hybrid map plays the
    role of the flux map of a synchronous machine: it is evaluated at the measured
    stator current and at the rotor flux linkage, which changes slowly. The rotor
    quantities can be scaled freely, as in `BaseInductionMachinePars`.

    """

    n_p: int
    R_s: float

    @property
    def cage(self) -> CageImpedance:
        """Impedance of the rotor cage."""
        ...

    def hybrid_map(self, i_s: complex, psi_r: complex) -> tuple[complex, complex]:
        """
        Hybrid map as a function of the stator current and the rotor flux linkage.

        Parameters
        ----------
        i_s : complex
            Stator current (A).
        psi_r : complex
            Rotor flux linkage (Vs).

        Returns
        -------
        tuple[complex, complex]
            Stator flux linkage (Vs) and rotor current (A), in the coordinates of the
            arguments.

        """
        ...

    def linearize_hybrid_map(
        self, i_s: complex, psi_r: complex
    ) -> HybridMapLinearization:
        """
        Hybrid map and its partial derivatives.

        Parameters
        ----------
        i_s : complex
            Stator current (A).
        psi_r : complex
            Rotor flux linkage (Vs).

        Returns
        -------
        HybridMapLinearization
            Hybrid map and its partial derivatives, in the coordinates of the arguments.

        """
        ...


# %%
@dataclass
class InductionMachineInvGammaPars(
    BaseInductionMachinePars, BaseInductionMachineControlPars
):
    """
    Inverse-Γ model parameters of an induction machine.

    These constant parameters can be used both in control systems and in the machine
    model. The magnetic model is::

        psi_s = L_sgm*i_s + psi_R
        psi_R = L_M*(i_s + i_R)

    where the rotor flux linkage `psi_R` and the rotor current `i_R` are scaled such
    that the leakage inductance is on the stator side.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    R_R : float
        Rotor resistance (Ω).
    L_sgm : float
        Leakage inductance (H).
    L_M : float
        Magnetizing inductance (H).
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    Attributes
    ----------
    alpha : float
        Inverse rotor time constant (rad/s).

    """

    n_p: int
    R_s: float
    R_R: float
    L_sgm: float
    L_M: float
    G_c: float = 0.0

    @property
    def alpha(self) -> float:
        return self.R_R / self.L_M

    @property
    def cage(self) -> CageImpedance:
        """Impedance of the rotor cage, i.e., the rotor resistance."""
        return CageImpedance([self.R_R])

    def magnetic_map(
        self,
        psi_s_dq: complex | np.ndarray,
        psi_r_dq: complex | np.ndarray,
        exp_j_theta_m: complex | np.ndarray,
    ) -> tuple[complex | np.ndarray, complex | np.ndarray, float | np.ndarray]:
        """Magnetic map, the rotor quantities being `psi_R` and `i_R`."""
        i_s_dq = (psi_s_dq - psi_r_dq) / self.L_sgm
        i_r_dq = psi_r_dq / self.L_M - i_s_dq
        return i_s_dq, i_r_dq, _torque(i_s_dq, psi_s_dq)

    def hybrid_map(self, i_s: complex, psi_r: complex) -> tuple[complex, complex]:
        """Hybrid map, the rotor quantities being `psi_R` and `i_R`."""
        return self.L_sgm * i_s + psi_r, psi_r / self.L_M - i_s

    def linearize_hybrid_map(
        self, i_s: complex, psi_r: complex
    ) -> HybridMapLinearization:
        """Hybrid map and its partial derivatives, which are constant."""
        psi_s, i_r = self.hybrid_map(i_s, psi_r)
        return HybridMapLinearization(
            psi_s, i_r, self.L_sgm * _EYE, _EYE, _EYE / self.L_M
        )


# %%
@dataclass
class InductionMachinePars(BaseInductionMachinePars, BaseInductionMachineControlPars):
    """
    Γ-model parameters of an induction machine.

    These parameters can be used both in control systems and in the machine model. The
    magnetic model is [#Sle1989]_::

        psi_s = L_s*(i_s + i_r)
        psi_r = psi_s + L_ell*i_r

    The main-flux saturation is modeled by providing a callable `L_s` and the deep-bar
    effect by providing the cage impedance as `R_r`.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    R_r : float | CageImpedance
        Rotor resistance (Ω) or, for modeling the deep-bar effect, the cage impedance.
    L_ell : float
        Leakage inductance (H).
    L_s : float | Callable[[float], float]
        Stator inductance (H). If callable, it should be a function of the stator flux
        linkage magnitude (Vs), e.g., `StatorInductance`, and the magnetizing current
        ``psi/L_s(psi)`` should increase with the flux linkage magnitude `psi`.
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    References
    ----------
    .. [#Sle1989] Slemon, "Modelling of induction machines for electric drives," IEEE
       Trans. Ind. Appl., 1989, https://doi.org/10.1109/28.44251

    """

    n_p: int
    R_s: float
    R_r: float | CageImpedance
    L_ell: float
    L_s: float | Callable[[float], float]
    G_c: float = 0.0

    @property
    def cage(self) -> CageImpedance:
        """Impedance of the rotor cage."""
        return _cage_impedance(self.R_r)

    def magnetic_map(
        self,
        psi_s_dq: complex | np.ndarray,
        psi_r_dq: complex | np.ndarray,
        exp_j_theta_m: complex | np.ndarray,
    ) -> tuple[complex | np.ndarray, complex | np.ndarray, float | np.ndarray]:
        """Magnetic map."""
        i_r_dq = (psi_r_dq - psi_s_dq) / self.L_ell
        i_s_dq = psi_s_dq / get_value(self.L_s, abs(psi_s_dq)) - i_r_dq
        return i_s_dq, i_r_dq, _torque(i_s_dq, psi_s_dq)

    def _psi_s(self, i_s: complex, psi_r: complex) -> complex:
        """Stator flux linkage as a function of the stator current and rotor flux."""
        # The stator flux linkage is parallel to psi = psi_r + L_ell*i_s, and its
        # magnitude p solves p*(1 + L_ell/L_s(p)) = abs(psi)
        psi, L_s = psi_r + self.L_ell * i_s, self.L_s
        if not callable(L_s):
            return L_s / (L_s + self.L_ell) * psi
        if psi == 0:
            return 0j
        x = abs(psi)
        p = cast(float, brentq(lambda p: p * (1 + self.L_ell / L_s(p)) - x, 0, x))
        return p / x * psi

    def hybrid_map(self, i_s: complex, psi_r: complex) -> tuple[complex, complex]:
        """Hybrid map."""
        psi_s = self._psi_s(i_s, psi_r)
        return psi_s, (psi_r - psi_s) / self.L_ell

    def linearize_hybrid_map(
        self, i_s: complex, psi_r: complex
    ) -> HybridMapLinearization:
        """Hybrid map and its partial derivatives."""
        psi_s, i_r = self.hybrid_map(i_s, psi_r)
        L_s, L_ell = self.L_s, self.L_ell
        if not callable(L_s):
            L_t = L_s * L_ell / (L_s + L_ell) * _EYE
        else:
            # The magnetizing current p/L_s(p), extended to an odd function of p, has
            # the conductance 1/L_s(p) tangentially and its derivative radially. The
            # leakage conductance 1/L_ell adds to both.
            p, h = abs(psi_s), H_PSI
            g_c = 1 / L_s(p) + 1 / L_ell
            g_t = ((p + h) / L_s(p + h) - (p - h) / L_s(abs(p - h))) / (2 * h)
            g_t += 1 / L_ell
            e = np.array([psi_s.real, psi_s.imag]) / p if p > 0 else np.array([1.0, 0])
            radial = np.outer(e, e)
            L_t = radial / g_t + (_EYE - radial) / g_c
        S = L_t / L_ell
        return HybridMapLinearization(psi_s, i_r, L_t, S, (_EYE - S) / L_ell)


# %%
@dataclass
class SaturatedInductionMachinePars(
    BaseInductionMachinePars, BaseInductionMachineControlPars
):
    """
    Parameters of an induction machine with a general magnetic model.

    The magnetic model is specified as a current map (stator and rotor currents as
    functions of the stator and rotor flux linkages), which can include the saturation
    of the main flux and of the leakage flux as well as their mutual effects. The
    machine model uses the current map. The control systems use the hybrid map (see
    `BaseInductionMachineControlPars`), which the class solves from the current map
    iteratively at each evaluation. A class of its own that implements the hybrid map
    directly is faster.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    R_r : float | CageImpedance
        Rotor resistance (Ω) or, for modeling the deep-bar effect, the cage impedance.
    current_map_fcn : Callable[[complex, complex], tuple[complex, complex]]
        Stator current (A) and rotor current (A) as functions of the stator flux linkage
        (Vs) and the rotor flux linkage (Vs). The quantities are complex space vectors
        in any common coordinates, and both currents are positive into the windings. The
        function should also accept arrays and be differentiable.
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    Notes
    -----
    The magnetic model is lossless if the currents are the gradients of `W`, i.e., the
    stator current is ``dW/dpsi_sd + 1j*dW/dpsi_sq`` and the rotor current is
    ``dW/dpsi_rd + 1j*dW/dpsi_rq``, where `W` is the field energy multiplied by 2/3 and
    the flux linkages are ``psi_s = psi_sd + 1j*psi_sq`` and ``psi_r = psi_rd +
    1j*psi_rq``. Furthermore, `W` should depend only on the magnitudes of the flux
    linkages and on the angle between them, so that the map is the same in any
    coordinates. These conditions are not checked. As an example, the Γ model with
    constant inductances corresponds to::

        W = abs(psi_s)**2/(2*L_s) + abs(psi_r - psi_s)**2/(2*L_ell)

    Examples
    --------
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

    References
    ----------
    .. [#Tuo2010] Tuovinen, Hinkkanen, Luomi, "Modeling of saturation due to main and
       leakage flux interaction in induction machines," IEEE Trans. Ind. Appl., 2010,
       https://doi.org/10.1109/TIA.2010.2045210

    """

    n_p: int
    R_s: float
    R_r: float | CageImpedance
    current_map_fcn: Callable[
        [complex | np.ndarray, complex | np.ndarray],
        tuple[complex | np.ndarray, complex | np.ndarray],
    ]
    G_c: float = 0.0
    # Partial derivatives of the hybrid map at zero flux, which give the initial values
    # of the iterations
    _L_t0: np.ndarray = field(init=False, repr=False, compare=False)
    _S_0: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        self._L_t0, self._S_0, _ = self._incr(0j, 0j)

    @property
    def cage(self) -> CageImpedance:
        """Impedance of the rotor cage."""
        return _cage_impedance(self.R_r)

    def magnetic_map(
        self,
        psi_s_dq: complex | np.ndarray,
        psi_r_dq: complex | np.ndarray,
        exp_j_theta_m: complex | np.ndarray,
    ) -> tuple[complex | np.ndarray, complex | np.ndarray, float | np.ndarray]:
        """Magnetic map."""
        i_s_dq, i_r_dq = self.current_map_fcn(psi_s_dq, psi_r_dq)
        return i_s_dq, i_r_dq, _torque(i_s_dq, psi_s_dq)

    def _incr(
        self, psi_s: complex, psi_r: complex
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Partial derivatives of the hybrid map at the flux linkages."""
        # Jacobian matrix of the currents with respect to the flux linkages, by central
        # differences along the real and imaginary axes of psi_s and psi_r
        d = H_PSI * np.array([1, 1j, 0, 0, -1, -1j, 0, 0])
        currents = self.current_map_fcn(psi_s + d, psi_r + np.roll(d, 2))
        i_s, i_r = (np.asarray(i) for i in currents)
        d_i_s, d_i_r = i_s[:4] - i_s[4:], i_r[:4] - i_r[4:]
        J = np.array([np.real(d_i_s), np.imag(d_i_s), np.real(d_i_r), np.imag(d_i_r)])
        J /= 2 * H_PSI
        # Partial derivatives of the inverse map in the stator variables
        L_t = np.linalg.inv(J[:2, :2])
        S = -L_t @ J[:2, 2:]
        return L_t, S, J[2:, 2:] + J[2:, :2] @ S

    def _solve(self, i_s: complex, psi_r: complex) -> tuple[complex, complex]:
        """Stator flux linkage and rotor current solved from the current map."""

        def error(x: np.ndarray) -> list[float]:
            e = complex(self.current_map_fcn(complex(x[0], x[1]), psi_r)[0]) - i_s
            return [e.real, e.imag]

        x_0 = mat_vec(self._L_t0, i_s) + mat_vec(self._S_0, psi_r)
        sol = root(error, [x_0.real, x_0.imag], method="hybr", options={"xtol": 1e-12})
        psi_s = complex(sol.x[0], sol.x[1])
        i_r = complex(self.current_map_fcn(psi_s, psi_r)[1])
        # The residual is checked instead of sol.success, since the solver reports no
        # progress at the rounding error of the map, e.g., near zero current, hence the
        # absolute floor. A NaN residual, e.g., outside the domain of the map, fails
        # the check.
        if not np.hypot(*sol.fun) <= 1e-6 * max(abs(i_s), abs(i_r), 0.1):
            raise ValueError(f"Hybrid map not solved at {i_s}, {psi_r}: {sol.message}")
        return psi_s, i_r

    def hybrid_map(self, i_s: complex, psi_r: complex) -> tuple[complex, complex]:
        """Hybrid map, solved from the current map."""
        return self._solve(i_s, psi_r)

    def linearize_hybrid_map(
        self, i_s: complex, psi_r: complex
    ) -> HybridMapLinearization:
        """Hybrid map, solved from the current map, and its partial derivatives."""
        psi_s, i_r = self._solve(i_s, psi_r)
        return HybridMapLinearization(psi_s, i_r, *self._incr(psi_s, psi_r))


# %%
@dataclass
class SpatialSaturatedInductionMachinePars(BaseInductionMachinePars):
    """
    Parameters of a saturated induction machine with spatial harmonics.

    The magnetic model contains spatial harmonics (e.g., due to the slots) in addition
    to the saturation effects, i.e., it depends on the rotor angle. The class
    parametrizes the machine model only, since the control methods do not support
    spatial harmonics.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    R_s : float
        Stator resistance (Ω).
    R_r : float | CageImpedance
        Rotor resistance (Ω) or, for modeling the deep-bar effect, the cage impedance.
    magnetic_map_fcn : Callable[[complex, complex, complex], \
            tuple[complex, complex, float]]
        Stator current (A), rotor current (A), and electromagnetic torque (Nm) per pole
        pair as functions of the stator flux linkage (Vs), the rotor flux linkage (Vs),
        and the complex exponential of the electrical rotor angle. The space vectors are
        in rotor coordinates, and both currents are positive into the windings. The
        function should also accept arrays.
    G_c : float, optional
        Core-loss conductance (S), connected between the stator resistance and the
        magnetic model, defaults to 0 (no core losses).

    Notes
    -----
    The magnetic model is lossless if the currents are the gradients of `W`, i.e., the
    stator current is ``dW/dpsi_sd + 1j*dW/dpsi_sq`` and the rotor current is
    ``dW/dpsi_rd + 1j*dW/dpsi_rq``, and the torque per pole pair is::

        tau_m = 3/2*(imag(i_s*conj(psi_s)) - dW/dtheta_m)

    where `W` is the field energy multiplied by 2/3, as a function of the flux linkages
    and the electrical rotor angle `theta_m`. These conditions are not checked.

    """

    n_p: int
    R_s: float
    R_r: float | CageImpedance
    magnetic_map_fcn: Callable[
        [complex | np.ndarray, complex | np.ndarray, complex | np.ndarray],
        tuple[complex | np.ndarray, complex | np.ndarray, float | np.ndarray],
    ]
    G_c: float = 0.0

    @property
    def cage(self) -> CageImpedance:
        """Impedance of the rotor cage."""
        return _cage_impedance(self.R_r)

    def magnetic_map(
        self,
        psi_s_dq: complex | np.ndarray,
        psi_r_dq: complex | np.ndarray,
        exp_j_theta_m: complex | np.ndarray,
    ) -> tuple[complex | np.ndarray, complex | np.ndarray, float | np.ndarray]:
        """Magnetic map."""
        return self.magnetic_map_fcn(psi_s_dq, psi_r_dq, exp_j_theta_m)


# %%
def inv_gamma_pars(
    par: BaseInductionMachineControlPars,
    cage: CageImpedance,
    psi_r: complex,
    lin: HybridMapLinearization,
) -> InductionMachineInvGammaPars:
    """
    Inverse-Γ model parameters at an operating point, as used by the control systems.

    A lossless magnetic model without spatial harmonics and without a preferred
    direction of rotation can be written in the form::

        psi_s = L_sgm*i_s + k*psi_r
        i_r = psi_r/L_r - k*i_s

    where `L_sgm`, `k`, and `L_r` are real coefficients that depend on the operating
    point. They are approximated by the partial derivatives of the hybrid map `lin` for
    changes perpendicular to the rotor flux linkage `psi_r`, which give them exactly if
    the stator current is parallel to the rotor flux linkage, e.g., at no load. The cage
    `cage` of the machine is approximated by its low-frequency equivalent, i.e., the DC
    resistance in series with the DC inductance, which is added to the rotor side. The
    model is then transformed to the inverse-Γ form. The core losses are omitted, as in
    the control systems.

    """
    L_sgm, k, G = (perpendicular(M, psi_r) for M in (lin.L_t, lin.S, lin.G_r))
    # DC inductance of the cage on the rotor side, which reduces the coupling by c
    L_0 = float(cage.L[0]) if cage.L.size else 0.0
    c = 1 / (1 + L_0 * G)
    return InductionMachineInvGammaPars(
        n_p=par.n_p,
        R_s=par.R_s,
        R_R=(c * k) ** 2 * float(cage.R[0]),
        L_sgm=L_sgm + c * L_0 * k**2,
        L_M=c * k**2 / G,
    )


def no_load_point(
    par: BaseInductionMachineControlPars, psi_s: float
) -> tuple[float, float]:
    """
    Stator current (A) and rotor flux linkage (Vs) at no load in the steady state at the
    stator flux magnitude `psi_s` (Vs), solved from the hybrid map.
    """

    # At no load, the rotor current is zero, and the stator current, the stator flux,
    # and the rotor flux are parallel
    def error(x: list[float]) -> list[float]:
        psi_s_x, i_r = par.hybrid_map(complex(x[0]), complex(x[1]))
        return [psi_s_x.real - psi_s, i_r.real]

    # Initial values from the hybrid map linearized at zero flux
    _, _, L_t, S, G_r = par.linearize_hybrid_map(0j, 0j)
    i_s = psi_s / (L_t[0, 0] + S[0, 0] ** 2 / G_r[0, 0])
    sol = root(error, [i_s, S[0, 0] * i_s / G_r[0, 0]], options={"xtol": 1e-12})
    if not (abs(sol.fun[0]) <= 1e-6 * psi_s and abs(sol.fun[1]) <= 1e-6 * sol.x[0]):
        raise ValueError(f"No-load point not solved at {psi_s} Vs: {sol.message}")
    return float(sol.x[0]), float(sol.x[1])
