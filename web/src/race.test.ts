import assert from "node:assert/strict";
import { test } from "node:test";
import { poseAt, progress } from "./race.ts";

const path = [
  [0, 0, 0],
  [1, 1, 0],
  [9, 4, 0],
];

test("a pose is interpolated by distance, ignoring timing", () => {
  assert.deepEqual(poseAt(path, 0.5), [2, 0]);
  assert.deepEqual(poseAt(path, 1), [4, 0]);
  assert.deepEqual(poseAt(path, -1), [0, 0]);
});

test("the arm does not move until its planner has finished", () => {
  const run = { planner: "PRM", ok: true, seconds: 0.5, length: 4, points: path };
  assert.equal(progress(run, 0.4, 2).planning, true);
  assert.equal(progress(run, 1.5, 2).fraction, 0.5);
  assert.equal(progress(run, 9, 2).arrived, true);
});

test("a failed run never leaves the start", () => {
  assert.equal(progress({ planner: "PRM", ok: false, seconds: 0, length: null, points: [] }, 10, 2).fraction, 0);
});
