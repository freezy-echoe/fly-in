"""Fly-in launcher: ``python3 fly_in.py <map> [--visual] [--stats]``."""

import sys

from flyin.cli import main

if __name__ == "__main__":
    sys.exit(main())
