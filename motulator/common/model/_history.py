"""Saved signals of the system models."""

from collections.abc import Iterable
from dataclasses import fields, is_dataclass
from operator import attrgetter
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:
    from motulator.common.model._base import Subsystem


class SignalHistory:
    """
    Saved signals of a model.

    A sample consists of the time and all the signals of the subsystems, i.e., the
    fields of their inputs, states, and outputs. The samples are converted to arrays in
    blocks, which take less memory.

    Parameters
    ----------
    subsystems : Iterable[Subsystem]
        Subsystems of the model.

    """

    BLOCK_SIZE = 500

    def __init__(self, subsystems: Iterable["Subsystem"]) -> None:
        self._subsystems = list(subsystems)
        # Signals by the subsystem and the name. An output replaces the state and the
        # input with the same name.
        self._signals: dict[tuple[Subsystem, str], attrgetter[Any]] = {
            (s, name): attrgetter(f"{group}.{name}")
            for s in self._subsystems
            for group in ("inp", "state", "out")
            for name in get_field_names(getattr(s, group))
        }
        self._samples: list[list[Any]] = []
        self._blocks: list[list[np.ndarray]] = []

    def __len__(self) -> int:
        """Number of the saved samples."""
        return len(self._samples) + sum(len(block[0]) for block in self._blocks)

    def save(self, t: float) -> None:
        """Save the present signals at the instant `t`."""
        self._samples.append(self._get_sample(t))
        if len(self._samples) == self.BLOCK_SIZE:
            self._convert()

    def save_arrays(
        self, t: np.ndarray, signals: dict["Subsystem", dict[str, np.ndarray]]
    ) -> None:
        """Save the signals given as arrays at the instants `t`."""
        self._convert()
        names = ["t", *(name for _, name in self._signals)]
        arrays = (signals[s][name] for s, name in self._signals)
        block = [np.array(x) for x in (t, *arrays)]
        n = len(block[0])
        if any(len(x) != n for x in block):
            raise ValueError("The signals must have as many samples as the time")
        if n == 0:
            return
        sample = self._get_sample(block[0].item(0))
        for name, x, x0 in zip(names, block, sample, strict=True):
            if x.shape[1:] != np.shape(x0):
                raise ValueError(f"Invalid shape {x.shape} of {name}")
        self._blocks.append(block)

    def _get_sample(self, t: float) -> list[Any]:
        """Get the sample at `t`, with the functions of time evaluated."""
        sample: list[Any] = [t]
        for (subsystem, _), get in self._signals.items():
            x = get(subsystem)
            if callable(x):
                x = x(t)
            # Arrays and lists are copied, since they may be updated in place
            sample.append(x.copy() if isinstance(x, (np.ndarray, list)) else x)
        return sample

    def _convert(self) -> None:
        """Convert the samples to arrays."""
        if self._samples:
            self._blocks.append(
                [_to_array(x) for x in zip(*self._samples, strict=True)]
            )
            self._samples = []

    def get_arrays(self) -> tuple[np.ndarray, dict["Subsystem", SimpleNamespace]]:
        """Get the time and the signals of the subsystems."""
        self._convert()
        if self._blocks:
            t, *signals = (np.concatenate(x) for x in zip(*self._blocks, strict=True))
        else:
            present = [get(s) for (s, _), get in self._signals.items()]
            t, *signals = (np.empty((0, *np.shape(x))) for x in (0.0, *present))
        ts = {s: SimpleNamespace() for s in self._subsystems}
        for (s, name), x in zip(self._signals, signals, strict=True):
            setattr(ts[s], name, x)
        return t, ts


def get_field_names(group: Any) -> list[str]:
    """Get the names of the fields of a dataclass or of another object."""
    if group is None:
        return []
    return [f.name for f in fields(group)] if is_dataclass(group) else list(vars(group))


def _to_array(values: tuple[Any, ...]) -> np.ndarray:
    """Convert to an array, integers to real numbers."""
    x = np.array(values)
    return x.astype(float) if x.dtype.kind in "iu" else x
