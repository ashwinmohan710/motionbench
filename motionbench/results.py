"""Join the planners' recorded runs to their problems and measure each path."""

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PLANNERS = ["RRTConnect", "RRTstar", "PRM", "BKPIECE"]


def path_length(points: list[list[float]]) -> float:
    """Total joint motion in radians. Each point is [time, q1..q7]."""
    return sum(math.dist(a[1:], b[1:]) for a, b in zip(points, points[1:], strict=False))


def median(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    middle = len(ordered) // 2
    return ordered[middle] if len(ordered) % 2 else (ordered[middle - 1] + ordered[middle]) / 2


def scoreboard(runs: list[dict]) -> list[dict]:
    """Per planner: solved count, median planning time and path length, and how often it was best."""
    solved: dict[tuple, list[dict]] = {}
    for run in runs:
        if run["ok"]:
            solved.setdefault((run["family"], run["index"]), []).append(run)
    fastest = [min(group, key=lambda r: r["seconds"])["planner"] for group in solved.values()]
    shortest = [min(group, key=lambda r: path_length(r["points"]))["planner"] for group in solved.values()]
    board = []
    for planner in PLANNERS:
        mine = [r for r in runs if r["planner"] == planner]
        good = [r for r in mine if r["ok"]]
        board.append(
            {
                "planner": planner,
                "tried": len(mine),
                "solved": len(good),
                "median_seconds": median([r["seconds"] for r in good]),
                "median_length": median([path_length(r["points"]) for r in good]),
                "fastest": fastest.count(planner),
                "shortest": shortest.count(planner),
            }
        )
    return board


def load(root: Path = ROOT) -> tuple[list[dict], dict]:
    problems = json.loads((root / "problems" / "problems.json").read_text())
    results = json.loads((root / "recordings" / "results.json").read_text())
    return problems, results


def one(problems: list[dict], results: dict, family: str, index: int) -> dict:
    problem = next((p for p in problems if p["family"] == family and p["index"] == index), None)
    if problem is None:
        raise KeyError((family, index))
    runs = [r for r in results["runs"] if r["family"] == family and r["index"] == index]
    return {
        **problem,
        "budget": results["budget"],
        "runs": [{**r, "length": path_length(r["points"]) if r["ok"] else None} for r in runs],
    }
