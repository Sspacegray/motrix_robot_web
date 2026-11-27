// Pure read-only geometry, Bézier curve, semantic zone, and toolbar a11y helpers
// for Unified Robust-Nav P0+P1 in Motphys Robot Web. (Zero network or control API imports.)

/**
 * Evaluate a 2D Cubic Bézier curve at parameter t in [0, 1].
 * @param {[number, number]} p0
 * @param {[number, number]} c1
 * @param {[number, number]} c2
 * @param {[number, number]} p1
 * @param {number} t
 * @returns {[number, number]}
 */
export function evalCubicBezier2D(p0, c1, c2, p1, t) {
  const u = 1 - t;
  const uu = u * u;
  const tt = t * t;
  return [
    uu * u * p0[0] + 3 * uu * t * c1[0] + 3 * u * tt * c2[0] + tt * t * p1[0],
    uu * u * p0[1] + 3 * uu * t * c1[1] + 3 * u * tt * c2[1] + tt * t * p1[1],
  ];
}

/**
 * Evaluate the unnormalized 2D tangent vector B'(t) of a Cubic Bézier curve.
 */
export function evalBezierTangent2D(p0, c1, c2, p1, t) {
  const u = 1 - t;
  const dx =
    3 * u * u * (c1[0] - p0[0]) +
    6 * u * t * (c2[0] - c1[0]) +
    3 * t * t * (p1[0] - c2[0]);
  const dy =
    3 * u * u * (c1[1] - p0[1]) +
    6 * u * t * (c2[1] - c1[1]) +
    3 * t * t * (p1[1] - c2[1]);
  return [dx, dy];
}

/**
 * Generate smooth default Cubic Bézier control points (cp1, cp2) between p0 and p1.
 * bendRatio > 0 arcs laterally perpendicular to the chord for immediate visual curving.
 */
export function makeSmoothControlPoints(p0, p1, bendRatio = 0.16) {
  const dx = p1[0] - p0[0];
  const dy = p1[1] - p0[1];
  const len = Math.hypot(dx, dy) || 1e-6;
  const nx = -dy / len;
  const ny = dx / len;
  const offset = len * bendRatio;
  const z0 = p0[2] || 0;
  const z1 = p1[2] || 0;
  return {
    cp1: [
      Math.round((p0[0] + dx / 3 + nx * offset) * 1000) / 1000,
      Math.round((p0[1] + dy / 3 + ny * offset) * 1000) / 1000,
      Math.round((z0 + (z1 - z0) / 3) * 1000) / 1000,
    ],
    cp2: [
      Math.round((p0[0] + (2 * dx) / 3 + nx * offset) * 1000) / 1000,
      Math.round((p0[1] + (2 * dy) / 3 + ny * offset) * 1000) / 1000,
      Math.round((z0 + (2 * (z1 - z0)) / 3) * 1000) / 1000,
    ],
  };
}

/**
 * Shortest Euclidean distance from point (px, py) to segment AB.
 */
export function pointToSegmentDist2D(px, py, ax, ay, bx, by) {
  const vx = bx - ax;
  const vy = by - ay;
  const lenSq = vx * vx + vy * vy;
  if (lenSq < 1e-12) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / lenSq));
  return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
}

/**
 * Approximate shortest Euclidean distance from (px, py) to a Cubic Bézier curve.
 */
export function pointToBezierDist2D(px, py, p0, c1, c2, p1, samples = 20) {
  let best = Infinity;
  let prev = p0;
  for (let i = 1; i <= samples; i++) {
    const cur = evalCubicBezier2D(p0, c1, c2, p1, i / samples);
    const d = pointToSegmentDist2D(px, py, prev[0], prev[1], cur[0], cur[1]);
    if (d < best) best = d;
    prev = cur;
  }
  return best;
}

/**
 * Ray-casting point-in-polygon check for Keepout / Speed-Limit semantic zones.
 */
export function pointInPolygon2D(x, y, poly) {
  if (!Array.isArray(poly) || poly.length < 3) return false;
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0];
    const yi = poly[i][1];
    const xj = poly[j][0];
    const yj = poly[j][1];
    const intersect = yi > y !== yj > y && x < ((xj - xi) * (y - yi)) / (yj - yi + 1e-18) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

/**
 * Find the nearest road-network node within maxDistM world meters.
 */
export function findNearestRoadNode(roadNetwork, wx, wy, maxDistM = 0.7) {
  const nodes = roadNetwork?.nodes || [];
  let best = null;
  let bestDist = maxDistM;
  for (const n of nodes) {
    const d = Math.hypot((n.x || 0) - wx, (n.y || 0) - wy);
    if (d <= bestDist) {
      bestDist = d;
      best = n;
    }
  }
  return best;
}

/**
 * Find the nearest road-network edge index within maxDistM world meters.
 */
export function findNearestRoadEdge(roadNetwork, wx, wy, maxDistM = 0.65) {
  const nodes = roadNetwork?.nodes || [];
  const edges = roadNetwork?.edges || [];
  const byId = new Map(nodes.map((n) => [n.id, n]));
  let bestIdx = -1;
  let bestDist = maxDistM;
  for (let i = 0; i < edges.length; i++) {
    const e = edges[i];
    const na = byId.get(e.from);
    const nb = byId.get(e.to);
    if (!na || !nb) continue;
    const p0 = [na.x, na.y];
    const p1 = [nb.x, nb.y];
    const isBez = e.curve_type === "bezier" && Array.isArray(e.cp1) && Array.isArray(e.cp2);
    const d = isBez
      ? pointToBezierDist2D(wx, wy, p0, e.cp1, e.cp2, p1, 18)
      : pointToSegmentDist2D(wx, pyOr(wy), p0[0], p0[1], p1[0], p1[1]);
    if (d <= bestDist) {
      bestDist = d;
      bestIdx = i;
    }
  }
  return bestIdx;
}

function pyOr(v) {
  return Number.isFinite(v) ? v : 0;
}

/**
 * Summarize road network + audit + zones metrics for compact HUD display.
 */
export function computeRoadNetworkStats(roadNetwork, auditReport, zones) {
  const nodes = roadNetwork?.nodes || [];
  const edges = roadNetwork?.edges || [];
  const bezierEdges = edges.filter((e) => e.curve_type === "bezier").length;
  const grazingEdges = auditReport?.grazing_edges ?? 0;
  const zoneList = Array.isArray(zones) ? zones : [];
  const keepoutCount = zoneList.filter((z) => z.type === "keepout").length;
  const speedCount = zoneList.filter((z) => z.type === "speed_limit").length;
  return {
    nodeCount: nodes.length,
    edgeCount: edges.length,
    bezierEdges,
    grazingEdges,
    keepoutCount,
    speedCount,
  };
}

/**
 * Format hierarchical self-recovery level (L0..L3) into Chinese pill text + badge class.
 */
export function formatRecoveryBadge(level, state) {
  const lv = Number(level) || 0;
  const st = String(state || "NORMAL").toUpperCase();
  if (lv >= 3 || st.includes("REROUTE")) {
    return { text: "L3 封路重算", cls: "badge-failed" };
  }
  if (lv === 2 || st.includes("ESCAPE")) {
    return { text: "L2 360°脱困", cls: "badge-pending" };
  }
  if (lv === 1 || st.includes("CLEAR")) {
    return { text: "L1 清图重规划", cls: "badge-pending" };
  }
  return { text: "L0 正常巡航", cls: "badge-passed" };
}

/**
 * Install roving-tabindex keyboard navigation on a role="toolbar" element ONLY when
 * native HTML focusgroup is not supported by the browser.
 */
export function applyFocusgroupFallback(toolbarEl) {
  if (!toolbarEl) return () => {};
  if (typeof HTMLElement !== "undefined" && "focusGroup" in HTMLElement.prototype) {
    return () => {};
  }
  const getItems = () => Array.from(toolbarEl.querySelectorAll("button"));
  const items = getItems();
  items.forEach((b, i) => {
    b.tabIndex = i === 0 ? 0 : -1;
  });

  const onFocusIn = ({ target }) => {
    const curItems = getItems();
    if (curItems.includes(target)) {
      curItems.forEach((b) => {
        b.tabIndex = b === target ? 0 : -1;
      });
    }
  };

  const onKeyDown = (e) => {
    const curItems = getItems();
    const idx = curItems.indexOf(document.activeElement);
    if (idx < 0 || curItems.length === 0) return;
    const vertical = toolbarEl.getAttribute("aria-orientation") === "vertical";
    const rtl = typeof getComputedStyle === "function" && getComputedStyle(toolbarEl).direction === "rtl";
    const steps = vertical
      ? { ArrowDown: 1, ArrowUp: -1 }
      : { ArrowRight: rtl ? -1 : 1, ArrowLeft: rtl ? 1 : -1 };
    let nextIdx = -1;
    if (e.key in steps) {
      nextIdx = (idx + steps[e.key] + curItems.length) % curItems.length;
    } else if (e.key === "Home") {
      nextIdx = 0;
    } else if (e.key === "End") {
      nextIdx = curItems.length - 1;
    } else {
      return;
    }
    e.preventDefault();
    curItems.forEach((b, i) => {
      b.tabIndex = i === nextIdx ? 0 : -1;
    });
    curItems[nextIdx].focus();
  };

  toolbarEl.addEventListener("focusin", onFocusIn);
  toolbarEl.addEventListener("keydown", onKeyDown);
  return () => {
    toolbarEl.removeEventListener("focusin", onFocusIn);
    toolbarEl.removeEventListener("keydown", onKeyDown);
  };
}
