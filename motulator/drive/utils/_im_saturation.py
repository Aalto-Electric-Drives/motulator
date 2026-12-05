"""Saturation model of induction machines."""

from dataclasses import dataclass

import numpy as np


def _like[T: (float, np.ndarray)](x: T, y: float | np.ndarray) -> T:
    """Return `y` as an array if `x` is an array, otherwise as a float."""
    if isinstance(x, np.ndarray):
        return np.asarray(y)
    return float(y)


@dataclass
class StatorInductance:
    """
    Saturable stator inductance.

    The stator inductance as a function of the stator flux linkage magnitude `psi` is
    ``L_s = L_su/(1 + (psi/c)**S)`` [#Mol2021]_. An instance can be given as the
    stator inductance `L_s` of `InductionMachinePars`.

    Parameters
    ----------
    L_su : float
        Unsaturated inductance (H).
    c : float
        Flux linkage (Vs) at which the inductance is half of `L_su`.
    S : float
        Positive exponent.

    References
    ----------
    .. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill
       identification of an induction motor model including deep-bar and saturation
       characteristics," IEEE Trans. Ind. Appl., 2021,
       https://doi.org/10.1109/TIA.2021.3089458

    """

    L_su: float
    c: float
    S: float

    def __call__[T: (float, np.ndarray)](self, psi: T) -> T:
        """
        Chord inductance.

        Parameters
        ----------
        psi : float | ndarray
            Flux linkage magnitude (Vs).

        Returns
        -------
        float | ndarray
            Chord inductance (H).

        """
        return _like(psi, self.L_su / (1 + (abs(psi) / self.c) ** self.S))

    def incremental[T: (float, np.ndarray)](self, psi: T) -> T:
        """
        Incremental inductance.

        Parameters
        ----------
        psi : float | ndarray
            Flux linkage magnitude (Vs).

        Returns
        -------
        float | ndarray
            Incremental inductance (H).

        """
        return _like(
            psi, self.L_su / (1 + (1 + self.S) * (abs(psi) / self.c) ** self.S)
        )

    def flux[T: (float, np.ndarray)](self, i: T) -> T:
        """
        Flux linkage at a given magnetizing current.

        Parameters
        ----------
        i : float | ndarray
            Magnetizing current (A).

        Returns
        -------
        float | ndarray
            Flux linkage (Vs).

        """
        # Newton's method from min(L_su*|i|, c*(L_su*|i|/c)**(1/(S + 1))), where the
        # convex magnetizing current exceeds |i| and decreases monotonically to it
        psi_u = np.asarray(self.L_su * i, dtype=float)
        psi = psi_u / np.maximum(1.0, np.abs(psi_u) / self.c) ** (self.S / (self.S + 1))
        for _ in range(12):
            psi = psi - (psi / self(psi) - i) * self.incremental(psi)
        return _like(i, psi)
