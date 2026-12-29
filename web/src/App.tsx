import { useEffect, useRef, useState } from "react";
import { Curves } from "./Curves.tsx";
import { COLOURS, LABELS, progress, type Overview, type Problem } from "./race.ts";
import { createScene } from "./scene.ts";

const FAMILIES: Record<string, string> = { bookshelf_small: "Small bookshelf", bookshelf_tall: "Tall bookshelf", box: "Open box", cage: "Cage" };
const SPEED = 3; // radians of joint motion a second, the same for every arm

async function get<T>(url: string): Promise<T> {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url} failed`);
  return response.json();
}

export function App() {
  const [overview, setOverview] = useState<Overview | null>(null);
  const [which, setWhich] = useState({ family: "bookshelf_tall", index: 4 });
  const [problem, setProblem] = useState<Problem | null>(null);
  const [clock, setClock] = useState(0);
  const [playing, setPlaying] = useState(true);
  const [rate, setRate] = useState(1);
  const [followed, setFollowed] = useState<string | null>(null);
  const [ready, setReady] = useState(false);
  const [error, setError] = useState("");
  const host = useRef<HTMLDivElement>(null);
  const scene = useRef<ReturnType<typeof createScene> | null>(null);

  useEffect(() => {
    scene.current = createScene(host.current!, () => setReady(true));
    get<Overview>("/api/overview").then(setOverview, () => setError("The server did not answer."));
    return () => scene.current?.dispose();
  }, []);

  useEffect(() => {
    let live = true;
    get<Problem>(`/api/problem/${which.family}/${which.index}`).then((p) => {
      if (!live) return;
      setProblem(p);
      setClock(0);
      setPlaying(true);
    });
    return () => {
      live = false;
    };
  }, [which]);

  useEffect(() => {
    if (problem) scene.current?.show(problem);
  }, [problem, ready]);

  const finish = problem ? Math.max(0, ...problem.runs.filter((r) => r.ok).map((r) => r.seconds + (r.length ?? 0) / SPEED)) : 0;
  useEffect(() => {
    if (!playing || !ready || !problem) return;
    let frame = 0;
    let last = performance.now();
    const tick = (now: number) => {
      const step = (Math.min(now - last, 100) / 1000) * rate;
      last = now;
      setClock((c) => Math.min(c + step, finish));
      frame = requestAnimationFrame(tick);
    };
    frame = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(frame);
  }, [playing, ready, problem, rate, finish]);

  const states = problem?.runs.map((run) => ({ run, ...progress(run, clock, SPEED) })) ?? [];
  const fractions = Object.fromEntries(states.map((s) => [s.run.planner, s.fraction]));
  const winner = states.filter((s) => s.run.ok).sort((a, b) => a.run.seconds + a.run.length! / SPEED - (b.run.seconds + b.run.length! / SPEED))[0];
  const lead = followed ?? winner?.run.planner ?? null;

  useEffect(() => scene.current?.pose(fractions, lead), [clock, problem, ready, lead]);

  const over = clock >= finish && finish > 0;
  const siblings = overview?.problems.filter((p) => p.family === which.family) ?? [];

  return (
    <main>
      <header>
        <h1>MotionBench</h1>
        <p>Four planners, one arm, the same reach. The clock includes the time each spends thinking.</p>
      </header>
      <nav aria-label="Problem">
        {Object.entries(FAMILIES).map(([key, label]) => (
          <button key={key} aria-pressed={which.family === key} onClick={() => setWhich({ family: key, index: 1 })}>
            {label}
          </button>
        ))}
        <select aria-label="Problem number" value={which.index} onChange={(e) => setWhich({ ...which, index: Number(e.target.value) })}>
          {siblings.map((p) => (
            <option key={p.index} value={p.index}>{`Problem ${p.index} (${p.goal_clear ? `${p.solved} of 4 solve it` : "goal blocked"})`}</option>
          ))}
        </select>
      </nav>
      <div className="stage">
        <div ref={host} className="view" />
        {(error || !ready) && <p className="loading">{error || "Loading the arm..."}</p>}
        <ol className="lanes">
          {states.map((s) => (
            <li key={s.run.planner} style={{ "--c": COLOURS[s.run.planner] } as React.CSSProperties}>
              <button aria-pressed={lead === s.run.planner} disabled={!s.run.ok} onClick={() => setFollowed(s.run.planner)}>
                <b>{LABELS[s.run.planner]}</b>
                <span>
                  {!s.run.ok
                    ? clock >= (problem?.budget ?? 0) || over
                      ? "no path found"
                      : "thinking"
                    : s.planning
                      ? "thinking"
                      : s.arrived
                        ? `there in ${(s.run.seconds + s.run.length! / SPEED).toFixed(2)} s`
                        : "moving"}
                </span>
                <small>{s.run.ok && !s.planning ? `planned in ${s.run.seconds.toFixed(2)} s, path ${s.run.length!.toFixed(1)} rad` : "\u00a0"}</small>
                <i style={{ width: `${s.fraction * 100}%` }} />
              </button>
            </li>
          ))}
        </ol>
      </div>
      <div className="transport">
        <button
          className="play"
          onClick={() => {
            if (over) setClock(0);
            setPlaying(over || !playing);
          }}
        >
          {over ? "Race again" : playing ? "Pause" : "Play"}
        </button>
        <output>{clock.toFixed(2)} s</output>
        <input type="range" aria-label="Race clock" min="0" max={finish || 1} step="0.01" value={clock} onChange={(e) => { setPlaying(false); setClock(Number(e.target.value)); }} />
        <select aria-label="Playback speed" value={rate} onChange={(e) => setRate(Number(e.target.value))}>
          <option value={0.25}>Quarter speed</option>
          <option value={1}>Real time</option>
          <option value={3}>3x</option>
        </select>
      </div>
      {problem && <Curves runs={problem.runs} fractions={fractions} />}
      {overview && (
        <section>
          <h2>All {overview.problems.filter((p) => p.goal_clear).length} problems with a reachable goal</h2>
          <div className="table">
            <table>
              <thead>
                <tr>
                  <th>Planner</th>
                  <th>Solved</th>
                  <th>Median planning time</th>
                  <th>Median path</th>
                  <th>Fastest to plan</th>
                  <th>Shortest path</th>
                </tr>
              </thead>
              <tbody>
                {overview.scoreboard.map((s) => (
                  <tr key={s.planner}>
                    <th style={{ color: COLOURS[s.planner] }}>{LABELS[s.planner]}</th>
                    <td>{s.solved} of {s.tried}</td>
                    <td>{s.median_seconds?.toFixed(2) ?? "–"} s</td>
                    <td>{s.median_length?.toFixed(1) ?? "–"} rad</td>
                    <td>{s.fastest}</td>
                    <td>{s.shortest}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          <p className="note">
            Planned with MoveIt 2 and OMPL, {overview.budget} seconds allowed each. Problems from MotionBenchMaker (Rice University). Arms move at one shared joint speed here, not robot timing.
          </p>
        </section>
      )}
    </main>
  );
}
