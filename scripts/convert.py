"""Turn MotionBenchMaker's Panda datasets into the plain text file the C++ planner reads.

Download problems/panda.zip as described in the MotionBenchMaker repository, unpack it, then:

    python scripts/convert.py path/to/unpacked problems
"""

import io
import json
import sys
import zipfile
from pathlib import Path

import yaml

FAMILIES = ["bookshelf_small", "bookshelf_tall", "box", "cage"]
PER_FAMILY = 15
JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
SHAPES = {"box": 3, "cylinder": 2, "sphere": 1}


def problem(family: str, index: int, scene: dict, request: dict) -> dict:
    state = request["start_state"]["joint_state"]
    start = dict(zip(state["name"], state["position"], strict=True))
    goal = {c["joint_name"]: c["position"] for c in request["goal_constraints"][0]["joint_constraints"]}
    objects = []
    for item in scene["world"]["collision_objects"]:
        for shape, pose in zip(item["primitives"], item["primitive_poses"], strict=True):
            objects.append(
                {
                    "name": item["id"],
                    "shape": shape["type"],
                    "size": [round(v, 5) for v in shape["dimensions"][: SHAPES[shape["type"]]]],
                    "position": [round(v, 5) for v in pose["position"]],
                    "orientation": [round(v, 5) for v in pose["orientation"]],
                }
            )
    return {
        "family": family,
        "index": index,
        "start": [round(start[j], 6) for j in JOINTS],
        "goal": [round(goal[j], 6) for j in JOINTS],
        "objects": objects,
    }


def as_text(problems: list[dict]) -> str:
    lines = []
    for p in problems:
        lines.append(f"problem {p['family']} {p['index']}")
        lines.append("start " + " ".join(map(str, p["start"])))
        lines.append("goal " + " ".join(map(str, p["goal"])))
        for o in p["objects"]:
            values = [*o["size"], *o["position"], *o["orientation"]]
            lines.append(f"{o['shape']} {o['name']} " + " ".join(map(str, values)))
        lines.append("end")
    return "\n".join(lines) + "\n"


def main(source: Path, out: Path):
    problems = []
    for family in FAMILIES:
        with zipfile.ZipFile(io.BytesIO((source / f"{family}_panda.zip").read_bytes())) as archive:
            names = {Path(n).name: n for n in archive.namelist()}
            for index in range(1, PER_FAMILY + 1):
                scene = yaml.safe_load(archive.read(names[f"scene{index:04d}.yaml"]))
                request = yaml.safe_load(archive.read(names[f"request{index:04d}.yaml"]))
                problems.append(problem(family, index, scene, request))
    out.mkdir(exist_ok=True)
    (out / "problems.json").write_text(json.dumps(problems, separators=(",", ":")))
    (out / "problems.txt").write_text(as_text(problems))
    print(len(problems), "problems")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
