"""Optional simulation backends; imports are lazy."""

from pathlib import Path

from ..mobile import MOBILE_NAMES
from ..protocol import CONTROL_PORT, NAMES, PORT

MODEL_XML = {
    "dach": Path("runtime/build/model/xml/robot.xml"),
    "dam": Path("runtime/build/DAM_TRON2A/xml/robot.xml"),
}


def add_connection_arguments(parser):
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--control-port", type=int, default=CONTROL_PORT)


def add_model_arguments(parser):
    parser.add_argument("--model", choices=MODEL_XML, help="dach (default) or dam (mobile)")
    parser.add_argument("--xml", type=Path, help="custom robot.xml, infer the model unless --model is set")


def motor_order(joints, model):
    """Match the entire motor set, independently of the order in the MJCF."""
    for name, order in (("dach", NAMES), ("dam", NAMES + MOBILE_NAMES)):
        if model in (None, name) and len(joints) == len(order) and set(joints) == set(order):
            return name, order
    raise ValueError(f"unexpected motor joints for {model or 'dach or dam'}: {list(joints)}")


def create_plant(backend, xml=None, *, model=None):
    if model is not None and model not in MODEL_XML:
        raise ValueError(f"unknown robot model {model!r}")
    if xml is None:
        model = model or "dach"
        xml = MODEL_XML[model]
        if not xml.is_file():
            raise FileNotFoundError(f"{xml} missing. Run runtime/prepare.py --model {model} "
                                    "with the firmware or pass --xml.")
    if backend == "mujoco":
        from .mujoco import MuJoCoPlant
        return MuJoCoPlant(xml, model=model)
    if backend == "isaac":
        from .isaac import IsaacPlant
        return IsaacPlant(xml, model=model)
    raise ValueError(f"unknown simulation backend {backend!r}")
