import json

from fastapi.testclient import TestClient

from motionbench import results
from motionbench.server import app
from scripts.convert import as_text, problem

client = TestClient(app)


def run(planner, seconds, points, ok=True, index=1):
    return {
        "family": "box",
        "index": index,
        "planner": planner,
        "ok": ok,
        "seconds": seconds,
        "points": points,
    }


def test_path_length_is_total_joint_motion():
    assert results.path_length([[0, 0, 0], [1, 3, 4], [2, 3, 5]]) == 6


def test_scoreboard_counts_wins_only_among_solved_runs():
    short, long = [[0, 0], [1, 1]], [[0, 0], [1, 5]]
    board = results.scoreboard(
        [run("RRTConnect", 0.1, long), run("PRM", 0.5, short), run("RRTstar", 0.0, [], ok=False)]
    )
    by_name = {row["planner"]: row for row in board}
    assert by_name["RRTConnect"]["fastest"] == 1 and by_name["PRM"]["shortest"] == 1
    assert by_name["RRTstar"]["solved"] == 0 and by_name["RRTstar"]["median_seconds"] is None


def test_a_dataset_problem_becomes_planner_text():
    joints = [f"panda_joint{i}" for i in range(1, 8)]
    can = {"id": "Can1", "primitives": [{"type": "cylinder", "dimensions": [0.14, 0.03]}]}
    can["primitive_poses"] = [{"position": [0.5, 0, 0.2], "orientation": [0, 0, 0, 1]}]
    request = {
        "start_state": {"joint_state": {"name": joints, "position": [0] * 7}},
        "goal_constraints": [{"joint_constraints": [{"joint_name": j, "position": 1} for j in joints]}],
    }
    text = as_text([problem("box", 3, {"world": {"collision_objects": [can]}}, request)])
    assert text.splitlines() == [
        "problem box 3",
        "start 0 0 0 0 0 0 0",
        "goal 1 1 1 1 1 1 1",
        "cylinder Can1 0.14 0.03 0.5 0 0.2 0 0 0 1",
        "end",
    ]


def test_every_recorded_path_runs_from_start_to_goal():
    problems, recorded = results.load()
    by_key = {(p["family"], p["index"]): p for p in problems}
    assert len(recorded["runs"]) == 4 * len(problems)
    for r in (r for r in recorded["runs"] if r["ok"]):
        p = by_key[r["family"], r["index"]]
        assert max(abs(a - b) for a, b in zip(r["points"][0][1:], p["start"], strict=True)) < 0.02
        assert max(abs(a - b) for a, b in zip(r["points"][-1][1:], p["goal"], strict=True)) < 0.02


def test_the_api_serves_a_problem_with_its_runs():
    board = client.get("/api/overview").json()
    assert len(board["problems"]) == len(json.loads((results.ROOT / "problems/problems.json").read_text()))
    assert all(isinstance(p["goal_clear"], bool) for p in board["problems"])
    assert len(client.get("/api/problem/box/1").json()["runs"]) == 4
    assert client.get("/api/problem/box/999").status_code == 404
