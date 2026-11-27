"""Entry points for Hydra."""

import click

import hydra_python.image_store.cli as image_store
from hydra_python.commands import run


@click.group()
def cli():
    """Run Hydra and inspect its outputs."""


cli.add_command(run.cli)


class TimingCommands(click.Group):
    def get_command(self, ctx, name):
        from hydra_python.commands.timing import cli as commands

        return commands.get_command(ctx, name)

    def list_commands(self, ctx):
        from hydra_python.commands.timing import cli as commands

        return commands.list_commands(ctx)


@cli.group(name="timing", cls=TimingCommands)
def timing():
    """Display timing information (requires hydra_python[plot])."""


cli.add_command(image_store.cli)
