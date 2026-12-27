"""Sample a different table placement at asset generation. No policy inputs."""

import argparse
import random
from pathlib import Path

from pxr import Usd

from examples.cabinet_usd import export
from tron2_sim.cabinet import Cabinet


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--seed", type=int)
    args = p.parse_args()
    rng = random.Random(args.seed)
    # Vary the furniture within the available floor space without moving the rack.
    offset = (rng.uniform(-0.042, 0.065), rng.uniform(-0.026, 0.11))
    export(args.folder, Cabinet(mass=0.5, friction=0.25, side_table=True))
    stage = Usd.Stage.Open(str(args.folder / "cabinet.usdc"))
    for obj in stage.GetPrimAtPath("/World/Cabinet").GetChildren():
        if obj.GetName().startswith("side_"):
            attr = obj.GetAttribute("xformOp:translate")
            t = attr.Get()
            attr.Set((t[0] + offset[0], t[1] + offset[1], t[2]))
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    main()
