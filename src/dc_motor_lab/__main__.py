"""Print the package version while the experiment CLI is being built."""

from . import __version__


def main() -> None:
    print(f"dc-motor-control-lab {__version__}")


if __name__ == "__main__":
    main()
