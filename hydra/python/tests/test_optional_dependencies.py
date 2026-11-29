"""Optional integrations do not prevent importing library modules."""

import importlib.util
import pathlib
import sys

import hydra_python
import numpy as np
import pytest


@pytest.mark.parametrize(
    "module_path",
    [
        "timing.py",
        "trajectory.py",
        "pipeline.py",
        "eval.py",
        "dataloaders/rosbag_dataloader.py",
        "commands/timing.py",
        "commands/main.py",
        "__main__.py",
        "image_store/__main__.py",
    ],
)
def test_import_without_optional_dependencies(monkeypatch, module_path):
    for name in (
        "matplotlib",
        "pandas",
        "seaborn",
        "spark_dsg",
        "ianvs",
        "hydra_python._hydra_bindings",
    ):
        monkeypatch.setitem(sys.modules, name, None)

    monkeypatch.setattr(hydra_python, "BINDINGS_ERROR", ImportError("not built"))
    path = pathlib.Path(hydra_python.__file__).parent / module_path
    name = "hydra_python." + module_path[:-3].replace("/", ".")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if module_path == "timing.py":
        stamps, durations = module.collate_timers(
            {"step": np.array([[1, 0.2], [2, 0.3]])}, ["step"]
        )
        np.testing.assert_array_equal(stamps, [1, 2])
        np.testing.assert_allclose(durations, [0.2, 0.3])
        with pytest.raises(ImportError, match=r"hydra_python\[plot\]"):
            module.plot_trends({}, [])
