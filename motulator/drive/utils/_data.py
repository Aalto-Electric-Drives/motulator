"""Data files of the examples."""

from pathlib import Path


def example_data(name: str) -> Path:
    """
    Get the path of a data file of the examples.

    Parameters
    ----------
    name : str
        Name of a file in the folder `motulator/drive/data`.

    Returns
    -------
    Path
        Path of the file.

    """
    return Path(__file__).parents[1] / "data" / name
