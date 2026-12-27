"""Export the compiled OEM DAM robot to a standalone USD articulation."""

import argparse

from tron2_sim.backends import MODEL_XML
from tron2_sim.backends.isaac_oem import export_isaac_oem


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True)
    parser.add_argument("--dam-xml", default=MODEL_XML["dam"])
    args = parser.parse_args()
    print(export_isaac_oem(args.out, args.dam_xml))


if __name__ == "__main__":
    main()
