# *motulator:* Motor Drive and Grid Converter Simulator in Python

*motulator* provides simulation models and control algorithms for electric machine drives and grid converter systems. The system models are simulated in the continuous-time domain, while the control algorithms run in discrete time, as they would in a real converter. The example control algorithms aim to be simple yet feasible.

```{toctree}
---
titlesonly:
caption: Getting Started
name: getting_started
maxdepth: 1
---
installation
usage
contributing
related_packages
```

```{toctree}
---
titlesonly:
caption: Examples
name: examples
maxdepth: 1
---
drive_examples/index
grid_examples/index
```

```{toctree}
---
titlesonly:
caption: System Models
name: models
maxdepth: 1
---
model/common/index
model/drive/index
model/grid/index
```

```{toctree}
---
titlesonly:
caption: Control Methods
name: controllers
maxdepth: 1
---
control/common/index
control/drive/index
control/grid/index
```

```{toctree}
---
titlesonly:
caption: Reference
name: reference
maxdepth: 1
---
API <autoapi/motulator/index>
bibliography
```

```{rubric} Acknowledgment
```

```{include} ../../README.md
---
start-after: '## Acknowledgment'
---
```
