"""Photo-based cabinet dimensions in metres. No manufacturer CAD or scale reference."""

import math
from dataclasses import dataclass
from xml.etree import ElementTree as ET

BLUE = (0.04, 0.32, 0.62)
AL = (0.67, 0.72, 0.76)
DARK = (0.075, 0.09, 0.12)
CREAM = (0.88, 0.81, 0.62)
STEEL = (0.76, 0.79, 0.81)
WHITE = (0.85, 0.86, 0.83)


@dataclass(frozen=True)
class Cabinet:
    diameter: float = 0.068
    height: float = 0.034
    mass: float = 0.26
    friction: float = 0.6
    shelf: float = 0.73
    front: float = 0.34
    slot: int = 1
    side_table: bool = False

    def __post_init__(self):
        if not (
            0.045 <= self.diameter <= 0.092
            and 0.023 <= self.height <= 0.06
            and 0.02 <= self.mass <= 2
            and 0.05 <= self.friction <= 2
            and self.slot in range(5)
        ):
            raise ValueError("part or slot outside fixture range")

    @property
    def center(self):
        return (self.front + 0.13, (2 - self.slot) * 0.14, self.shelf + self.height / 2)

    def part(self):
        # Local Z, radius and full thickness of the concentric tiers.
        h = self.height
        r = self.diameter / 2
        return [
            (-h / 2 + 0.004, r * 0.73, 0.008),
            (-h / 2 + 0.010, r * 0.87, 0.004),
            (0.006, r, h - 0.012),
        ]

    def geometry(self):
        """Name, shape, center, full box sizes or radius/height, color, yaw, collision."""
        items = []

        def box(name, x, y, z, a, b, c, color=AL, yaw=0, solid=True):
            items.append((name, "box", (x, y, z), (a, b, c), color, yaw, solid))

        def cyl(name, x, y, z, r, h, color=AL, solid=True):
            items.append((name, "cylinder", (x, y, z), (r, h), color, 0, solid))

        f = self.front
        z = self.shelf
        box("plinth", f + 0.22, 0, 0.06, 0.55, 1.08, 0.055, DARK)
        box("base", f + 0.22, 0, 0.255, 0.43, 0.90, 0.295, WHITE)
        for i, side in enumerate([-1, 1]):
            box(f"door{i}", f - 0.004, side * 0.22, 0.253, 0.018, 0.432, 0.278, WHITE)
            box(f"recess{i}", f - 0.016, side * 0.043, 0.25, 0.012, 0.048, 0.087, DARK)
            box(f"pull{i}", f - 0.028, side * 0.043, 0.25, 0.019, 0.014, 0.066, AL)
            for j, x in enumerate((f, f + 0.44)):
                box(f"post{i}_{j}", x, 0.463 * side, 0.851, 0.052, 0.052, 1.49, BLUE)
                cyl(f"foot{i}_{j}", x, 0.463 * side, 0.101, 0.038, 0.032, DARK)
                box(
                    f"rail{i}_{j}",
                    x - 0.029,
                    0.44 * side,
                    0.845,
                    0.01,
                    0.017,
                    1.425,
                    AL,
                )
        box("roof", f + 0.22, 0, 1.57, 0.49, 0.936, 0.052, BLUE)
        box("back", f + 0.452, 0, 1, 0.012, 0.91, 1.10, WHITE)
        for i, level in enumerate([0.45, z, 1.15, 1.365]):
            box(
                "table" if i == 1 else f"shelf{i}",
                f + 0.21,
                0,
                level - 0.013,
                0.424,
                0.884,
                0.026,
            )
            box(f"lip{i}", f - 0.002, 0, level - 0.021, 0.014, 0.883, 0.038, AL)
            for k in range(37):
                box(
                    f"vent{i}_{k}",
                    f - 0.01,
                    (k - 18) * 0.022,
                    level - 0.02,
                    0.001,
                    0.006,
                    0.019,
                    DARK,
                    solid=False,
                )
            for k in range(11):
                box(
                    f"fastener{i}_{k}",
                    f - 0.011,
                    (k - 5) * 0.081,
                    level - 0.008,
                    0.003,
                    0.008,
                    0.008,
                    DARK,
                    solid=False,
                )
        # Left hinged guard in its fully open position.
        for i, level in enumerate((0.43, 0.985, 1.52)):
            box(f"guard{i}", f - 0.043, 0.90, level, 0.037, 0.885, 0.045, BLUE)
            box(f"hinge{i}", f - 0.045, 0.455, level, 0.043, 0.03, 0.069, DARK)
        for i, y in enumerate((0.482, 1.325)):
            box(f"stile{i}", f - 0.043, y, 0.975, 0.04, 0.04, 1.13, BLUE)
        box("panel", f - 0.041, -0.465, 1.19, 0.035, 0.067, 0.25, WHITE)
        for i, col in enumerate(
            (
                (0.85, 0.09, 0.045),
                (0.92, 0.7, 0.04),
                (0.04, 0.54, 0.23),
                (0.04, 0.54, 0.23),
            )
        ):
            box(f"key{i}", f - 0.066, -0.465, 1.11 + 0.052 * i, 0.021, 0.03, 0.03, col)
        for i in range(5):
            x = f + 0.13
            y = (2 - i) * 0.14
            # Polygonal annulus, with an actual through hole.
            inner = self.diameter * 0.435 + 0.002
            outer = max(0.046, inner + 0.009)
            mid = (inner + outer) / 2
            for k in range(32):
                a = k * math.pi / 16
                box(
                    f"ring{i}_{k}",
                    x + mid * math.cos(a),
                    y + mid * math.sin(a),
                    z + 0.005,
                    outer - inner,
                    2 * outer * math.tan(math.pi / 32),
                    0.010,
                    CREAM,
                    a,
                )
            for k in range(3):
                a = k * 2 * math.pi / 3
                cyl(
                    f"hole{i}_{k}",
                    x + mid * math.cos(a),
                    y + mid * math.sin(a),
                    z + 0.0101,
                    0.002,
                    0.0002,
                    DARK,
                    False,
                )
            box(f"bracket{i}", f + 0.043, y, z + 0.003, 0.026, 0.052, 0.006, DARK)
            box(f"sensor{i}", f + 0.043, y, z + 0.014, 0.021, 0.036, 0.016, DARK)
            for k in [-1, 1]:
                cyl(
                    f"bolt{i}_{k + 1}",
                    f + 0.043,
                    y + 0.022 * k,
                    z + 0.007,
                    0.003,
                    0.003,
                )
            box(f"wire{i}", f + 0.021, y - 0.013, z + 0.006, 0.032, 0.003, 0.004, DARK)
            box(
                f"label{i}", f + 0.019, y - 0.013, z + 0.006, 0.011, 0.004, 0.005, WHITE
            )
            for j, level in enumerate((0.45, 1.15, 1.365)):
                box(
                    f"stop{i}_{j}",
                    f + 0.12,
                    y,
                    level + 0.012,
                    0.054,
                    0.064,
                    0.024,
                    DARK,
                )
                cyl(f"cap{i}_{j}", f + 0.12, y, level + 0.027, 0.021, 0.008, AL)
        if self.side_table:
            box("side_top", 0.25, 0.84, z - 0.015, 0.38, 0.55, 0.03, (0.53, 0.37, 0.21))
            for i, x in enumerate((0.18, 0.395)):
                for j, y in enumerate((0.61, 1.07)):
                    box(
                        f"side_leg{i}_{j}",
                        x,
                        y,
                        (z - 0.03) / 2,
                        0.038,
                        0.038,
                        z - 0.03,
                        DARK,
                    )
        return items

    def install(self, world, body, main):
        def vec(v):
            return " ".join(map(str, v))

        for name in ("table", "blue_block"):
            world.remove(world.find(f"geom[@name='{name}']"))
        for name, shape, pos, dims, col, yaw, solid in self.geometry():
            size = [v / 2 for v in dims] if shape == "box" else [dims[0], dims[1] / 2]
            geom = ET.SubElement(
                world,
                "geom",
                name=name,
                type=shape,
                pos=vec(pos),
                size=vec(size),
                rgba=vec((*col, 1)),
                group="1",
                euler=f"0 0 {yaw}",
                margin="0",
            )
            if not solid:
                geom.attrib.update(contype="0", conaffinity="0")
        body.set("pos", vec(self.center))
        tiers = self.part()
        total = sum(r * r * h for _, r, h in tiers)
        for i, (z, r, h) in enumerate(tiers):
            g = main if i == 2 else ET.SubElement(body, "geom", name=f"boss{i}")
            g.attrib.update(
                type="cylinder",
                pos=f"0 0 {z}",
                size=f"{r} {h / 2}",
                rgba=vec((*STEEL, 1)),
                group="1",
                mass=str(self.mass * r * r * h / total),
                margin="0",
                condim="4",
                solref=".003 1",
                priority="1",
                friction=f"{self.friction} .001 .0001",
            )
