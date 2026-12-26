"""Exercise two-finger contact, carrying, release, empty closure and slip.

Run with python -m examples.contact_pickup. The X/Z carriage isolates contact
physics from arm tracking. The target and distractor move freely under gravity.
"""

import argparse
import json
from pathlib import Path

from tron2_sim.contact_scene import ContactScene


def run():
    scene = ContactScene()
    stages = {"initial": scene.snapshot()}
    scene.lift()
    stages["lifted"] = scene.snapshot()
    scene.move()
    stages["moved"] = scene.snapshot()
    scene.release()
    stages["released"] = scene.snapshot()

    # Closure in free air must never be reported as a grasp.
    scene.gripper.close()
    scene.wait(.25)
    stages["empty"] = scene.snapshot()

    # A fresh pickup with saturated finger motors after lift. Gravity must
    # overcome static friction without any release command or object teleport.
    scene.reset()
    scene.lift()
    stages["before_force_loss"] = scene.snapshot()
    for name in ("grip_a", "grip_b"):
        scene.model.actuator(name).forcerange[:] = (-.14, .14)
    for _ in range(round(.6 / scene.dt)):
        scene.step()
        if "slip" not in stages and scene.gripper.get_state()["slipping"]:
            stages["slip"] = scene.snapshot()
    stages["dropped"] = scene.snapshot()

    start = stages["initial"]["object_pose"]
    lift_m = stages["lifted"]["object_pose"][2] - start[2]
    travel_m = stages["moved"]["object_pose"][0] - start[0]
    empty = stages["empty"]["gripper"]
    drop = stages["dropped"]["gripper"]
    released = stages["released"]["gripper"]
    checks = dict(
        pinch=all(stages[k]["gripper"]["holding"] and min(stages[k]["contact"].get("target", (0.,))) > 0
                  for k in ("lifted", "moved", "before_force_loss")),
        lift=lift_m >= .10 and stages["moved"]["object_pose"][2] - start[2] >= .10,
        carry=travel_m >= .10,
        release=released["opening"] > .99 and not released["holding"] and not released["dropped"]
                and abs(stages["released"]["object_pose"][2] - start[2]) < .001,
        empty=empty["opening"] < .01 and not empty["holding"] and not empty["dropped"],
        slip="slip" in stages,
        drop=drop["dropped"] and not drop["holding"] and drop["target_opening"] == 0
             and abs(stages["dropped"]["object_pose"][2] - start[2]) < .001,
        distractor=all(abs(s["distractor_pose"][2] - stages["initial"]["distractor_pose"][2]) < .001
                       for s in stages.values()),
    )
    return dict(checks=checks, lift_m=lift_m, travel_m=travel_m, stages=stages)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results/contact-pickup"))
    args = parser.parse_args()
    result = run()
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / "result.json"
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(path, result["checks"])
    if not all(result["checks"].values()):
        raise SystemExit(1)
