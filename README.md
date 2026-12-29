# MotionBench

Four motion planners race the same robot arm through the same shelves, boxes and cages.

![A Panda arm reaching into a bookshelf with one path per planner](docs/race.png)

Pick a problem and press Race again. Each planner's clock includes the time it spent planning, and then its arm follows the path it found. Below the race are the seven joint curves for each path and a table over all 60 problems.

## Results

One attempt per planner per problem, 5 seconds allowed, on a GitHub Actions runner.

| Planner | Solved | Median planning time | Median path |
| --- | --- | --- | --- |
| RRT-Connect | 41 of 60 | 0.12 s | 5.5 rad |
| RRT* | 8 of 60 | 5.02 s | 4.9 rad |
| PRM | 36 of 60 | 0.36 s | 5.4 rad |
| BKPIECE | 38 of 60 | 0.21 s | 5.4 rad |

A run counts as solved only if MoveIt reported success and every waypoint of the returned path was collision free when checked again. RRT* keeps improving its path until the time is up, so its planning time is always the full 5 seconds. These planners are randomized and each was run once, so expect the numbers to move from run to run. Medians are over the problems that planner solved, so they are not a like-for-like comparison between planners.

## What it is and is not

- Planning is real: MoveIt 2 with OMPL on ROS 2 Jazzy, on a Franka Panda model.
- The browser replays recorded plans. It does not plan.
- Arms move at one shared joint speed so paths can be compared. This is not robot execution timing.
- There is no physics simulation. Gazebo is not used.

## Run it

    python -m venv .venv && . .venv/bin/activate
    pip install -r requirements.txt
    (cd web && npm install && npm run build)
    uvicorn motionbench.server:app

Open http://127.0.0.1:8000.

## Plan the problems again

With Docker:

    docker run --rm -v "$PWD:/ws" ros:jazzy bash /ws/ros/race_in_ros.sh

This overwrites `recordings/results.json`. The same script runs in the Race workflow.

## Tests

    pip install -r requirements-dev.txt
    pytest && ruff check .
    (cd web && npm test)

## Data

The 60 problems are the first 15 from each of four Panda datasets (small bookshelf, tall bookshelf, open box, cage) in [MotionBenchMaker](https://github.com/KavrakiLab/motion_bench_maker), by the Kavraki Lab at Rice University, under the BSD license in `problems/LICENSE-MotionBenchMaker`. `scripts/convert.py` turns them into the text file the planner reads.
