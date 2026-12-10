"""Keep generated scan artifacts tied to one reconstruction."""
from pathlib import Path


def create_output(path):
    output = Path(path)
    try:
        output.mkdir(parents=True)
    except FileExistsError:
        raise SystemExit(f"Output path already exists: {output}. Choose a new directory "
                         "so files from different reconstructions cannot mix.") from None
