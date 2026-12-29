"""API for the race view."""

from fastapi import FastAPI, HTTPException
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.staticfiles import StaticFiles

from . import results

app = FastAPI(title="MotionBench")
app.add_middleware(GZipMiddleware, minimum_size=2000)
PROBLEMS, RESULTS = results.load()


@app.get("/api/overview")
def overview() -> dict:
    solved, clear = {}, {}
    for run in RESULTS["runs"]:
        key = f"{run['family']}/{run['index']}"
        solved[key] = solved.get(key, 0) + run["ok"]
        clear[key] = run.get("goal_clear", True)
    return {
        "budget": RESULTS["budget"],
        "problems": [
            {
                "family": p["family"],
                "index": p["index"],
                "solved": solved.get(f"{p['family']}/{p['index']}", 0),
                "goal_clear": clear.get(f"{p['family']}/{p['index']}", True),
            }
            for p in PROBLEMS
        ],
        # Problems whose goal pose touches the scene with this robot model are not the planners' failures.
        "scoreboard": results.scoreboard([r for r in RESULTS["runs"] if r.get("goal_clear", True)]),
    }


@app.get("/api/problem/{family}/{index}")
def problem(family: str, index: int) -> dict:
    try:
        return results.one(PROBLEMS, RESULTS, family, index)
    except KeyError as error:
        raise HTTPException(404, "unknown problem") from error


WEB = results.ROOT / "web" / "dist"
if WEB.exists():
    app.mount("/", StaticFiles(directory=WEB, html=True), name="web")
