"""``python -m hydra_python.image_store`` (same as ``hydra image-store``)."""

from .cli import cli

if __name__ == "__main__":
    cli(prog_name="python -m hydra_python.image_store")
