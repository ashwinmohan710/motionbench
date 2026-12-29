export type Run = { planner: string; ok: boolean; seconds: number; length: number | null; points: number[][] };
export type Obj = { name: string; shape: "box" | "cylinder" | "sphere"; size: number[]; position: number[]; orientation: number[] };
export type Problem = { family: string; index: number; start: number[]; goal: number[]; budget: number; objects: Obj[]; runs: Run[] };
export type Score = {
  planner: string;
  tried: number;
  solved: number;
  median_seconds: number | null;
  median_length: number | null;
  fastest: number;
  shortest: number;
};
export type Overview = { budget: number; problems: { family: string; index: number; solved: number; goal_clear: boolean }[]; scoreboard: Score[] };

export const COLOURS: Record<string, string> = { RRTConnect: "#27e0c0", RRTstar: "#ffc93c", PRM: "#ff5d73", BKPIECE: "#6db3ff" };
export const LABELS: Record<string, string> = { RRTConnect: "RRT-Connect", RRTstar: "RRT*", PRM: "PRM", BKPIECE: "BKPIECE" };

/** Joint angles a fraction of the way along a path, measured by distance travelled, not by time. */
export function poseAt(points: number[][], fraction: number): number[] {
  if (!points.length) return [];
  const done = [0];
  for (let i = 1; i < points.length; i++) done.push(done[i - 1] + Math.hypot(...points[i].slice(1).map((q, j) => q - points[i - 1][j + 1])));
  const want = Math.min(Math.max(fraction, 0), 1) * done[done.length - 1];
  let i = 1;
  while (i < points.length - 1 && done[i] < want) i++;
  if (points.length === 1) return points[0].slice(1);
  const span = done[i] - done[i - 1];
  const t = span ? (want - done[i - 1]) / span : 1;
  return points[i].slice(1).map((q, j) => points[i - 1][j + 1] + (q - points[i - 1][j + 1]) * t);
}

/** Where each planner is after `clock` seconds: still planning, then moving along its path at one shared joint speed. */
export function progress(run: Run, clock: number, speed: number): { planning: boolean; fraction: number; arrived: boolean } {
  if (!run.ok || clock < run.seconds) return { planning: true, fraction: 0, arrived: false };
  const fraction = run.length ? Math.min(((clock - run.seconds) * speed) / run.length, 1) : 1;
  return { planning: false, fraction, arrived: fraction >= 1 };
}
