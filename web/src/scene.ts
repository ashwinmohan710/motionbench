/** The arm, the obstacles of one problem, and a glowing trail for each planner's hand path. */
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { Line2 } from "three/examples/jsm/lines/Line2.js";
import { LineGeometry } from "three/examples/jsm/lines/LineGeometry.js";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import URDFLoader, { URDFRobot } from "urdf-loader";
import { COLOURS, poseAt, type Obj, type Problem } from "./race.ts";

const SAMPLES = 90;

function setJoints(robot: URDFRobot, joints: number[]) {
  joints.forEach((q, i) => robot.setJointValue(`panda_joint${i + 1}`, q));
  robot.setJointValue("panda_finger_joint1", 0.04);
  robot.setJointValue("panda_finger_joint2", 0.04);
}

export function createScene(host: HTMLElement, onReady: () => void) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x101418);
  const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 30);
  camera.up.set(0, 0, 1);
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  host.appendChild(renderer.domElement);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enablePan = false;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x2a323a, 1.7));
  const sun = new THREE.DirectionalLight(0xffffff, 1.5);
  sun.position.set(1.5, 1, 3);
  scene.add(sun);
  const grid = new THREE.GridHelper(5, 25, 0x2b353f, 0x1d252d).rotateX(Math.PI / 2);
  scene.add(grid);

  const obstacles = new THREE.Group();
  const trails = new THREE.Group();
  scene.add(obstacles, trails);
  let robot: URDFRobot | null = null;
  const ghosts = new Map<string, URDFRobot>();
  const lines = new Map<string, { line: Line2; head: THREE.Mesh }>();
  let problem: Problem | null = null;

  const materials = new Map<string, THREE.Material>();
  const paint = (key: string, make: () => THREE.Material) => materials.get(key) ?? materials.set(key, make()).get(key)!;

  const loadArm = (colour: string | null, done: (arm: URDFRobot) => void) => {
    const manager = new THREE.LoadingManager();
    const loader = new URDFLoader(manager);
    loader.loadMeshCb = (url, m, ready) => {
      new STLLoader(m).load(url, (geometry) => {
        geometry.computeVertexNormals();
        const material = colour
          ? paint(colour, () => new THREE.MeshBasicMaterial({ color: colour, transparent: true, opacity: 0.16, depthWrite: false }))
          : paint("solid", () => new THREE.MeshStandardMaterial({ color: 0xe8ecef, roughness: 0.4 }));
        ready(new THREE.Mesh(geometry, material));
      });
    };
    let arm: URDFRobot;
    loader.load("panda/panda.urdf", (loaded) => (arm = loaded));
    manager.onLoad = () => done(arm);
  };

  loadArm(null, (arm) => {
    robot = arm;
    scene.add(arm);
    if (problem) show(problem);
    onReady();
  });
  for (const [planner, colour] of Object.entries(COLOURS))
    loadArm(colour, (arm) => {
      arm.visible = false;
      ghosts.set(planner, arm);
      scene.add(arm);
      draw();
    });

  function obstacle(o: Obj) {
    const can = o.shape === "cylinder";
    const geometry =
      o.shape === "box"
        ? new THREE.BoxGeometry(o.size[0], o.size[1], o.size[2])
        : can
          ? new THREE.CylinderGeometry(o.size[1], o.size[1], o.size[0], 24).rotateX(Math.PI / 2)
          : new THREE.SphereGeometry(o.size[0], 24, 16);
    const solid = can || o.name.startsWith("Cube");
    const mesh = new THREE.Mesh(
      geometry,
      new THREE.MeshStandardMaterial({ color: solid ? 0xc9854a : 0x8fa6b8, transparent: !solid, opacity: solid ? 1 : 0.2, depthWrite: solid }),
    );
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 30), new THREE.LineBasicMaterial({ color: solid ? 0x6e431f : 0x9db4c6 }));
    mesh.add(edges);
    mesh.position.fromArray(o.position);
    mesh.quaternion.fromArray(o.orientation);
    return mesh;
  }

  /** Where the hand is for a list of joint angles. */
  function hand(joints: number[]) {
    setJoints(robot!, joints);
    robot!.updateMatrixWorld(true);
    return robot!.links["panda_hand"].localToWorld(new THREE.Vector3(0, 0, 0.1));
  }

  function show(next: Problem) {
    problem = next;
    obstacles.clear();
    trails.clear();
    lines.clear();
    next.objects.forEach((o) => obstacles.add(obstacle(o)));
    if (!robot) return;
    for (const run of next.runs) {
      if (!run.ok) continue;
      const points = Array.from({ length: SAMPLES }, (_, i) => hand(poseAt(run.points, i / (SAMPLES - 1))));
      const geometry = new LineGeometry();
      geometry.setPositions(points.flatMap((p) => [p.x, p.y, p.z]));
      const line = new Line2(geometry, new LineMaterial({ color: new THREE.Color(COLOURS[run.planner]).getHex(), linewidth: 3.5 }));
      line.userData.points = points;
      const head = new THREE.Mesh(new THREE.SphereGeometry(0.022, 16, 12), new THREE.MeshBasicMaterial({ color: COLOURS[run.planner] }));
      lines.set(run.planner, { line, head });
      trails.add(line, head);
    }
    // Look into the shelf from behind the arm, turned a little so depth reads.
    const middle = new THREE.Vector3();
    next.objects.forEach((o) => middle.add(new THREE.Vector3().fromArray(o.position)));
    middle.divideScalar(next.objects.length);
    const angle = Math.atan2(middle.y, middle.x) + Math.PI + 0.75;
    const narrow = Math.max(1, 1.3 / camera.aspect);
    controls.target.set(middle.x * 0.5, middle.y * 0.5, 0.35);
    camera.position.set(Math.cos(angle) * 2.1 * narrow, Math.sin(angle) * 2.1 * narrow, 0.35 + 1.15 * narrow).add(new THREE.Vector3(middle.x * 0.5, middle.y * 0.5, 0));
    controls.update();
  }

  /** `fractions` is how far each planner has moved; `lead` is the one whose arm is drawn solid. */
  function pose(fractions: Record<string, number>, lead: string | null) {
    if (!robot || !problem) return;
    for (const run of problem.runs) {
      const trail = lines.get(run.planner);
      const ghost = ghosts.get(run.planner);
      const fraction = fractions[run.planner] ?? 0;
      if (ghost) {
        ghost.visible = run.ok && fraction > 0 && run.planner !== lead;
        if (ghost.visible) setJoints(ghost, poseAt(run.points, fraction));
      }
      if (!trail) continue;
      const count = Math.floor(fraction * (SAMPLES - 1));
      trail.line.geometry.instanceCount = count;
      trail.line.visible = count > 0;
      trail.head.visible = fraction > 0;
      trail.head.position.copy(trail.line.userData.points[count]);
    }
    const chosen = problem.runs.find((r) => r.planner === lead && r.ok);
    setJoints(robot, chosen ? poseAt(chosen.points, fractions[chosen.planner] ?? 0) : problem.start);
    draw();
  }

  function draw() {
    const { clientWidth: width, clientHeight: height } = host;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    lines.forEach(({ line }) => (line.material as LineMaterial).resolution.set(width, height));
    renderer.render(scene, camera);
  }
  controls.addEventListener("change", draw);
  const watcher = new ResizeObserver(draw);
  watcher.observe(host);

  return {
    show,
    pose,
    dispose() {
      watcher.disconnect();
      controls.dispose();
      renderer.dispose();
      renderer.domElement.remove();
    },
  };
}
