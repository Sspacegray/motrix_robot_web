import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
  evalCubicBezier2D,
  evalBezierTangent2D,
  makeSmoothControlPoints,
  pointToBezierDist2D,
  pointInPolygon2D,
  findNearestRoadNode,
  findNearestRoadEdge,
  computeRoadNetworkStats,
  formatRecoveryBadge,
} from "../frontend/js/robust-nav-studio.js";

test("evalCubicBezier2D and makeSmoothControlPoints generate accurate curved trajectories", () => {
  const p0 = [0, 0, 0];
  const p1 = [6, 0, 0];
  const { cp1, cp2 } = makeSmoothControlPoints(p0, p1, 0.2);
  assert.ok(cp1[1] > 1.0 && cp2[1] > 1.0, "positive bendRatio arcs laterally");

  const start = evalCubicBezier2D(p0, cp1, cp2, p1, 0);
  const mid = evalCubicBezier2D(p0, cp1, cp2, p1, 0.5);
  const end = evalCubicBezier2D(p0, cp1, cp2, p1, 1);
  assert.ok(Math.hypot(start[0] - 0, start[1] - 0) < 1e-6);
  assert.ok(Math.hypot(end[0] - 6, end[1] - 0) < 1e-6);
  assert.ok(Math.abs(mid[0] - 3) < 1e-3 && mid[1] > 0.85, `mid expected ~(3, >0.85), got ${mid}`);

  const tan = evalBezierTangent2D(p0, cp1, cp2, p1, 0.5);
  assert.ok(tan[0] > 0 && Math.abs(tan[1]) < 1e-3, "symmetric arch midpoint tangent is horizontal");

  const dOn = pointToBezierDist2D(mid[0], mid[1], p0, cp1, cp2, p1);
  assert.ok(dOn < 0.02, `point on curve should have ~0 dist, got ${dOn}`);
});

test("pointInPolygon2D and road-network nearest pickers work accurately", () => {
  const sq = [[0, 0], [4, 0], [4, 4], [0, 4]];
  assert.equal(pointInPolygon2D(2, 2, sq), true);
  assert.equal(pointInPolygon2D(-0.5, 2, sq), false);
  assert.equal(pointInPolygon2D(5, 5, sq), false);

  const rn = {
    nodes: [
      { id: 1, x: 0, y: 0 },
      { id: 2, x: 4, y: 0 },
    ],
    edges: [
      { from: 1, to: 2, curve_type: "bezier", cp1: [1.3, 1.0, 0], cp2: [2.7, 1.0, 0] },
    ],
  };
  assert.equal(findNearestRoadNode(rn, 0.2, 0.1, 0.6)?.id, 1);
  assert.equal(findNearestRoadEdge(rn, 2.0, 0.78, 0.5), 0);
  assert.equal(findNearestRoadEdge(rn, 2.0, -3.0, 0.5), -1);

  const stats = computeRoadNetworkStats(rn, { grazing_edges: 1 }, [
    { type: "keepout" },
    { type: "speed_limit" },
  ]);
  assert.deepEqual(stats, {
    nodeCount: 2,
    edgeCount: 1,
    bezierEdges: 1,
    grazingEdges: 1,
    keepoutCount: 1,
    speedCount: 1,
  });

  assert.equal(formatRecoveryBadge(0, "NORMAL").text, "L0 正常巡航");
  assert.equal(formatRecoveryBadge(2, "L2_ESCAPE").text, "L2 360°脱困");
  assert.equal(formatRecoveryBadge(3, "L3_REROUTE").cls, "badge-failed");
});

test("robust-nav-studio stays strictly pure with zero network/control imports and navigation.js wires P0+P1 cleanly", async () => {
  const studioSrc = await readFile(new URL("../frontend/js/robust-nav-studio.js", import.meta.url), "utf8");
  assert.doesNotMatch(studioSrc, /import.*api\.js|fetch\(|\/api\//);

  const navSrc = await readFile(new URL("../frontend/js/tabs/navigation.js", import.meta.url), "utf8");
  assert.match(navSrc, /focusgroup="toolbar wrap"/);
  assert.match(navSrc, /navToolBezierBtn/);
  assert.match(navSrc, /navAuditRoadBtn/);
  assert.match(navSrc, /navAutoCenterBtn/);
  assert.match(navSrc, /navToolKeepoutBtn/);
  assert.match(navSrc, /navToolSpeedBtn/);
  assert.match(navSrc, /navRunRobustSimBtn/);
  assert.match(navSrc, /navTechPresetSelect/);
  assert.match(navSrc, /navStage1Chk/);
  assert.match(navSrc, /navStage4bChk/);
  assert.match(navSrc, /navJoystickPad/);
  assert.match(navSrc, /contentvisibilityautostatechange/);

  const apiSrc = await readFile(new URL("../frontend/js/api.js", import.meta.url), "utf8");
  assert.match(apiSrc, /auditRoadNetwork\(/);
  assert.match(apiSrc, /autoCenterRoadNetwork\(/);
  assert.match(apiSrc, /runRobustNavSim\(/);
  assert.match(apiSrc, /setRobustNavConfig\(/);
});
