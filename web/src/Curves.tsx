import { COLOURS, poseAt, type Run } from "./race.ts";

/** One small graph per joint, angle against progress along each planner's path. */
export function Curves({ runs, fractions }: { runs: Run[]; fractions: Record<string, number> }) {
  const good = runs.filter((r) => r.ok);
  const samples = good.map((r) => ({ planner: r.planner, poses: Array.from({ length: 60 }, (_, i) => poseAt(r.points, i / 59)) }));
  return (
    <div className="curves">
      {Array.from({ length: 7 }, (_, joint) => {
        const values = samples.flatMap((s) => s.poses.map((p) => p[joint]));
        const low = Math.min(...values) - 0.1;
        const high = Math.max(...values) + 0.1;
        const y = (q: number) => 70 - ((q - low) / (high - low)) * 64;
        return (
          <figure key={joint}>
            <figcaption>Joint {joint + 1}</figcaption>
            <svg viewBox="0 0 120 74" preserveAspectRatio="none" role="img" aria-label={`Joint ${joint + 1} angle along each path`}>
              {samples.map((s) => {
                const upto = Math.floor((fractions[s.planner] ?? 0) * 59);
                const d = (list: number[][]) => list.map((p, i) => `${i ? "L" : "M"}${(i / 59) * 120} ${y(p[joint]).toFixed(1)}`).join("");
                return (
                  <g key={s.planner} stroke={COLOURS[s.planner]}>
                    <path className="ahead" d={d(s.poses)} />
                    <path d={d(s.poses.slice(0, upto + 1))} />
                  </g>
                );
              })}
            </svg>
          </figure>
        );
      })}
    </div>
  );
}
