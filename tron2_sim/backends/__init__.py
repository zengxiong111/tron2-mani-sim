"""Optional simulation backends; imports are lazy."""


def create_plant(backend, xml):
    if backend == "mujoco":
        from .mujoco import MuJoCoPlant
        return MuJoCoPlant(xml)
    if backend == "isaac":
        from .isaac import IsaacPlant
        return IsaacPlant(xml)
    raise ValueError(f"unknown simulation backend {backend!r}")
