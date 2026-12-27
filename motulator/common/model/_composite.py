"""Composite of models sharing subsystems."""

from typing import Any

from motulator.common.model._base import (
    Model,
    ModelTimeSeries,
    Subsystem,
    Wiring,
    check_name,
)


# %%
class CompositeModel(Model[None]):
    """
    Composite of models sharing subsystems.

    The models are coupled through shared subsystem objects, e.g., a DC bus given to the
    models of a grid converter and a drive. The model of each controlled converter is
    driven by its own control system, see `Simulation`. The simulation starts from the
    common time of the models.

    Parameters
    ----------
    models : dict[str, Model]
        Models by name. The names are used for the control systems and the results, so
        they must be valid attribute names (not starting with an underscore, and not
        `t`).

    """

    def __init__(self, models: dict[str, Model]) -> None:
        subsystems: dict[str, Subsystem] = {}
        wiring: Wiring = {}
        converters = [m.converter for m in models.values() if m.converter is not None]
        if len({id(c) for c in converters}) < len(converters):
            raise ValueError("The models must have distinct converters")
        for name, mdl in models.items():
            check_name(name)
            for sub_name, subsystem in mdl.subsystems.items():
                if subsystem not in subsystems.values():
                    subsystems[f"{name}.{sub_name}"] = subsystem
            for (target, inp), source in mdl._wiring.items():
                if wiring.setdefault((target, inp), source) != source:
                    raise ValueError(
                        f"Conflicting connections to {type(target).__name__}.{inp}"
                    )
        self.converter = None
        self.converters = converters
        self.dc_bus = None
        self.models = models
        # The simulation checks that the models are at the same time
        self.t0 = max(mdl.t0 for mdl in models.values())
        self._dc_loads = {s for mdl in models.values() for s in mdl._dc_loads}
        self._wire(subsystems, wiring)
        for mdl in (self, *models.values()):
            mdl._combined = True  # No extensions any more


# %%
class CompositeModelTimeSeries:
    """
    Time series of the simulation results of a composite model.

    The time series of each model is stored as an attribute by the model name (e.g.,
    `drive`), see `ModelTimeSeries`. A subsystem shared by the models has the same time
    series in each of them.

    Parameters
    ----------
    mdl : CompositeModel
        Composite model whose models the time series cover.

    """

    def __init__(self, mdl: CompositeModel) -> None:
        ts = mdl.get_time_series()
        self.t = ts[0]
        for name, sub_mdl in mdl.models.items():
            setattr(self, name, ModelTimeSeries(sub_mdl, ts))

    def __getattr__(self, name: str) -> Any:
        """Declare the time series of the models for type checkers."""
        raise AttributeError(
            f"{type(self).__name__!r} object has no attribute {name!r}"
        )
