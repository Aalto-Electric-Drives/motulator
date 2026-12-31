"""Tests of importing the package."""

import subprocess
import sys


def test_import_without_matplotlib() -> None:
    """
    The models, controllers, and utilities are imported without matplotlib.

    The plotting functions import matplotlib when called.

    """
    code = (
        "import sys\n"
        "import motulator.drive.control, motulator.drive.model, motulator.drive.utils\n"
        "import motulator.grid.control, motulator.grid.model, motulator.grid.utils\n"
        "assert 'matplotlib' not in sys.modules\n"
    )
    subprocess.run([sys.executable, "-c", code], check=True)
