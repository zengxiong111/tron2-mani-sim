"""Compatibility launcher for the TRON2 RoboDojo fork.

Use python -m tron2_robodojo.verify_robodojo in the fork, or run
python -m examples.verify_robodojo --robodojo /path/to/tron2-robodojo
from the prepared simulation repository. All task code lives in the fork.
"""

import argparse
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument("--robodojo", type=Path)
    options, _ = parser.parse_known_args()
    if options.robodojo is not None:
        sys.path.insert(0, str(options.robodojo.resolve()))
    try:
        from tron2_robodojo.verify_robodojo import main as run
    except ModuleNotFoundError as exc:
        if exc.name != "tron2_robodojo":
            raise
        raise SystemExit(
            "Use --robodojo /path/to/tron2-robodojo or add that checkout to PYTHONPATH. "
            "Clone https://github.com/zengxiong111/tron2-robodojo.git (branch tron2)."
        ) from exc
    return run()


if __name__ == "__main__":
    main()
