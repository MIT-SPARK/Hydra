"""Smoke test for the installed hydra-eval wheel."""

from importlib.metadata import distribution

from click.testing import CliRunner


def test_timing_command():
    entry = next(
        ep
        for ep in distribution("hydra_eval").entry_points
        if ep.group == "console_scripts" and ep.name == "hydra-eval"
    )
    result = CliRunner().invoke(entry.load(), ["--help"])
    assert result.exit_code == 0, result.output
    assert "timing" in result.output
