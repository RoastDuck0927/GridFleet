"""Command-line entry point; simulation commands will arrive in later stages."""

import argparse

from gridfleet import __version__


def main() -> int:
    parser = argparse.ArgumentParser(
        prog="gridfleet", description="GridFleet warehouse simulation"
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    parser.parse_args()
    parser.print_help()
    return 0
