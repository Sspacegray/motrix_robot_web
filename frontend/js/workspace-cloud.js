// GraspNet-style camera-to-3D tabletop point cloud & foreground object reconstruction
// Pure ES module (no DOM dependencies) so both browser Three.js and Node tests can invoke it directly.

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function normalizeMatrix16(raw) {
  if (Array.isArray(raw) && raw.length === 16) return raw.map(Number);
  if (Array.isArray(raw) && raw.length === 4 && Array.isArray(raw[0])) {
    return raw.flat().map(Number);
  }
  return [
    0.0445721499, -0.9228290988, 0.3826222382, 0.0670441695,
    -0.9989983576, -0.0432506150, 0.0120692116, 0.0056091939,
    0.0054407519, -0.3827756411, -0.9238263951, 0.7683316509,
    0, 0, 0, 1,
  ];
}

/**
 * Intersect a pixel ray (u, v) from calibrated camera T_urdf_cam with horizontal plane z = tableZ.
 * Returns null if ray is parallel or points away from the plane.
 */
export function intersectPixelWithPlane(u, v, T, intr, tableZ = 0.0) {
  const rx = (u - intr.cx) / intr.fx;
  const ry = (v - intr.cy) / intr.fy;
  const rz = 1.0;

  // Direction in URDF frame: R * [rx, ry, rz]
  const dx = T[0] * rx + T[1] * ry + T[2] * rz;
  const dy = T[4] * rx + T[5] * ry + T[6] * rz;
  const dz = T[8] * rx + T[9] * ry + T[10] * rz;

  if (Math.abs(dz) < 1e-6) return null;
  const t = (tableZ - T[11]) / dz;
  if (t <= 0.05 || t > 3.5) return null;

  return {
    x: T[3] + dx * t,
    y: T[7] + dy * t,
    z: tableZ,
    t,
    dirX: dx,
    dirY: dy,
    dirZ: dz,
  };
}

/**
 * Project a live RGB frame (plus optional metric depth map) into URDF Z-up 3D workspace coordinates:
 *  - Colored RGB point cloud of the tabletop + elevated foreground object relief
 *  - Connected-component 3D bounding boxes of objects sitting in front of the arms
 *  - Camera frustum corners for visualizing cam_head FOV in Three.js
 */
export function projectCameraToWorkspaceCloud({
  rgba,
  width,
  height,
  calibration,
  depthM = null,
  stride = 3,
  maxReliefM = 0.082,
  foregroundThreshold = 28,
}) {
  if (!rgba || !width || !height) {
    return {
      positions: new Float32Array(0),
      colors: new Float32Array(0),
      pointCount: 0,
      foregroundCount: 0,
      objects: [],
      cameraOrigin: [0.067, 0.006, 0.768],
      frustumCorners: [],
      tableColor: [215, 215, 215],
    };
  }

  const T = normalizeMatrix16(calibration?.T_urdf_cam);
  const rawIntr = calibration?.intrinsics || {};
  const calibW = Number(rawIntr.width) || width;
  const calibH = Number(rawIntr.height) || height;
  const sx = width / calibW;
  const sy = height / calibH;
  const intr = {
    fx: (Number(rawIntr.fx) || 605.0) * sx,
    fy: (Number(rawIntr.fy) || 605.0) * sy,
    cx: (Number(rawIntr.cx) || calibW * 0.5) * sx,
    cy: (Number(rawIntr.cy) || calibH * 0.5) * sy,
  };

  const tableZ = Number.isFinite(Number(calibration?.table_z)) ? Number(calibration.table_z) : 0.0;
  const bounds = {
    x_min: 0.16,
    x_max: 0.62,
    y_min: -0.40,
    y_max: 0.40,
    z_min: -0.01,
    z_max: 0.35,
    ...(calibration?.workspace_bounds || {}),
  };

  const step = Math.max(1, Math.round(stride));
  const gw = Math.ceil(width / step);
  const gh = Math.ceil(height / step);
  const gridN = gw * gh;

  const valid = new Uint8Array(gridN);
  const pxX = new Float32Array(gridN);
  const pxY = new Float32Array(gridN);
  const pxZ = new Float32Array(gridN);
  const pxR = new Uint8Array(gridN);
  const pxG = new Uint8Array(gridN);
  const pxB = new Uint8Array(gridN);

  const sampleRs = [];
  const sampleGs = [];
  const sampleBs = [];

  const hasDepth = depthM && depthM.length === width * height;

  for (let gy = 0; gy < gh; gy++) {
    const v = Math.min(height - 1, gy * step);
    const rowOff = v * width;
    for (let gx = 0; gx < gw; gx++) {
      const u = Math.min(width - 1, gx * step);
      const gi = gy * gw + gx;
      const pi = (rowOff + u) * 4;
      const r = rgba[pi];
      const g = rgba[pi + 1];
      const b = rgba[pi + 2];

      let wx;
      let wy;
      let wz;
      if (hasDepth) {
        const dm = depthM[rowOff + u];
        if (!Number.isFinite(dm) || dm <= 0.12 || dm > 2.2) continue;
        const cx3 = ((u - intr.cx) / intr.fx) * dm;
        const cy3 = ((v - intr.cy) / intr.fy) * dm;
        const cz3 = dm;
        wx = T[0] * cx3 + T[1] * cy3 + T[2] * cz3 + T[3];
        wy = T[4] * cx3 + T[5] * cy3 + T[6] * cz3 + T[7];
        wz = T[8] * cx3 + T[9] * cy3 + T[10] * cz3 + T[11];
      } else {
        const hit = intersectPixelWithPlane(u, v, T, intr, tableZ);
        if (!hit) continue;
        wx = hit.x;
        wy = hit.y;
        wz = hit.z;
      }

      if (
        wx < bounds.x_min ||
        wx > bounds.x_max ||
        wy < bounds.y_min ||
        wy > bounds.y_max ||
        wz < bounds.z_min ||
        wz > bounds.z_max
      ) {
        continue;
      }

      // Exclude close base-side corners where the real Piper arms/grippers enter the bottom of cam_head FOV
      if (!hasDepth && wx < 0.27 && Math.abs(wy) > 0.26) {
        continue;
      }

      valid[gi] = 1;
      pxX[gi] = wx;
      pxY[gi] = wy;
      pxZ[gi] = wz;
      pxR[gi] = r;
      pxG[gi] = g;
      pxB[gi] = b;

      // Sample tabletop region (avoid edges) to estimate dominant table surface color
      if ((gx & 1) === 0 && (gy & 1) === 0 && wx > 0.18 && wx < 0.60 && Math.abs(wy) < 0.36) {
        sampleRs.push(r);
        sampleGs.push(g);
        sampleBs.push(b);
      }
    }
  }

  // Median RGB of workspace samples -> robust tabletop background color
  let tableR = 215;
  let tableG = 215;
  let tableB = 215;
  if (sampleRs.length >= 16) {
    sampleRs.sort((a, b) => a - b);
    sampleGs.sort((a, b) => a - b);
    sampleBs.sort((a, b) => a - b);
    const mid = Math.floor(sampleRs.length * 0.52);
    tableR = sampleRs[mid];
    tableG = sampleGs[mid];
    tableB = sampleBs[mid];
  }

  // Build raw foreground mask (color difference from tabletop surface, or real metric height above table)
  const fgRaw = new Uint8Array(gridN);
  const fgStrength = new Float32Array(gridN);
  const threshSq = foregroundThreshold * foregroundThreshold;

  for (let i = 0; i < gridN; i++) {
    if (!valid[i]) continue;
    if (hasDepth) {
      const h = pxZ[i] - tableZ;
      if (h > 0.012) {
        fgRaw[i] = 1;
        fgStrength[i] = clamp(h / maxReliefM, 0.2, 1.0);
      }
      continue;
    }
    const dr = pxR[i] - tableR;
    const dg = pxG[i] - tableG;
    const db = pxB[i] - tableB;
    // Weighted perceptual distance + chroma boost so colored objects on neutral tables separate cleanly
    const distSq = dr * dr * 0.34 + dg * dg * 0.44 + db * db * 0.22;
    const maxCh = Math.max(Math.abs(dr), Math.abs(dg), Math.abs(db));
    if (distSq > threshSq || maxCh > foregroundThreshold * 1.45) {
      fgRaw[i] = 1;
      fgStrength[i] = clamp(Math.sqrt(distSq) / (foregroundThreshold * 3.2), 0.25, 1.0);
    }
  }

  // 3x3 morphological majority filter to remove isolated pixel speckles
  const fg = new Uint8Array(gridN);
  for (let gy = 1; gy < gh - 1; gy++) {
    const row = gy * gw;
    for (let gx = 1; gx < gw - 1; gx++) {
      const i = row + gx;
      if (!fgRaw[i]) continue;
      let cnt = 0;
      for (let oy = -1; oy <= 1; oy++) {
        const r2 = (gy + oy) * gw;
        for (let ox = -1; ox <= 1; ox++) {
          if (fgRaw[r2 + gx + ox]) cnt++;
        }
      }
      if (cnt >= 4) fg[i] = 1;
    }
  }

  // 2-pass Chamfer distance transform on foreground mask -> smooth volumetric 3D relief height
  const distGrid = new Float32Array(gridN);
  if (!hasDepth) {
    const INF = 1e6;
    for (let i = 0; i < gridN; i++) {
      distGrid[i] = fg[i] ? INF : 0;
    }
    for (let gy = 0; gy < gh; gy++) {
      const row = gy * gw;
      for (let gx = 0; gx < gw; gx++) {
        const i = row + gx;
        if (!fg[i]) continue;
        let d = distGrid[i];
        if (gx > 0) d = Math.min(d, distGrid[i - 1] + 1);
        if (gy > 0) d = Math.min(d, distGrid[i - gw] + 1);
        if (gx > 0 && gy > 0) d = Math.min(d, distGrid[i - gw - 1] + 1.414);
        if (gx < gw - 1 && gy > 0) d = Math.min(d, distGrid[i - gw + 1] + 1.414);
        distGrid[i] = d;
      }
    }
    for (let gy = gh - 1; gy >= 0; gy--) {
      const row = gy * gw;
      for (let gx = gw - 1; gx >= 0; gx--) {
        const i = row + gx;
        if (!fg[i]) continue;
        let d = distGrid[i];
        if (gx < gw - 1) d = Math.min(d, distGrid[i + 1] + 1);
        if (gy < gh - 1) d = Math.min(d, distGrid[i + gw] + 1);
        if (gx < gw - 1 && gy < gh - 1) d = Math.min(d, distGrid[i + gw + 1] + 1.414);
        if (gx > 0 && gy < gh - 1) d = Math.min(d, distGrid[i + gw - 1] + 1.414);
        distGrid[i] = d;
      }
    }
  }

  // Estimate physical meters per grid step on tabletop (~0.0014m/px * step)
  const cellMeters = 0.00145 * step;

  // Apply 3D relief elevation along camera-up / +Z for foreground object pixels
  let validCount = 0;
  let fgCount = 0;
  for (let i = 0; i < gridN; i++) {
    if (!valid[i]) continue;
    validCount++;
    if (fg[i]) {
      fgCount++;
      if (!hasDepth) {
        const radiusM = Math.min(distGrid[i], 32) * cellMeters;
        const relief = clamp(0.012 + Math.sqrt(radiusM) * 0.22 * (0.72 + 0.28 * fgStrength[i]), 0.010, maxReliefM);
        pxZ[i] = tableZ + relief;
      }
    }
  }

  // Connected-component clustering for 3D foreground object bounding boxes
  const visited = new Uint8Array(gridN);
  const queue = new Int32Array(gridN);
  const rawObjects = [];
  const minClusterCells = Math.max(10, Math.round(140 / (step * step)));

  for (let i = 0; i < gridN; i++) {
    if (!fg[i] || visited[i]) continue;
    let head = 0;
    let tail = 0;
    queue[tail++] = i;
    visited[i] = 1;

    let count = 0;
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let minZ = Infinity;
    let maxZ = -Infinity;
    let sumR = 0;
    let sumG = 0;
    let sumB = 0;

    while (head < tail) {
      const cur = queue[head++];
      const gx = cur % gw;
      const gy = (cur - gx) / gw;
      const x = pxX[cur];
      const y = pxY[cur];
      const z = pxZ[cur];
      count++;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
      sumR += pxR[cur];
      sumG += pxG[cur];
      sumB += pxB[cur];

      const nbs = [
        gx > 0 ? cur - 1 : -1,
        gx < gw - 1 ? cur + 1 : -1,
        gy > 0 ? cur - gw : -1,
        gy < gh - 1 ? cur + gw : -1,
      ];
      for (let k = 0; k < 4; k++) {
        const nb = nbs[k];
        if (nb >= 0 && fg[nb] && !visited[nb]) {
          visited[nb] = 1;
          queue[tail++] = nb;
        }
      }
    }

    if (count < minClusterCells) continue;
    const dx = Math.max(0.018, maxX - minX);
    const dy = Math.max(0.018, maxY - minY);
    const dz = Math.max(0.022, maxZ - tableZ);
    // Ignore gigantic full-table shadows or tiny noise
    if (dx > 0.48 && dy > 0.65) continue;

    rawObjects.push({
      pointCount: count,
      min: [minX, minY, tableZ],
      max: [maxX, maxY, Math.max(maxZ, tableZ + 0.024)],
      center: [(minX + maxX) * 0.5, (minY + maxY) * 0.5, tableZ + dz * 0.5],
      size: [dx, dy, dz],
      meanRgb: [Math.round(sumR / count), Math.round(sumG / count), Math.round(sumB / count)],
    });
  }

  rawObjects.sort((a, b) => b.pointCount - a.pointCount);
  const objects = rawObjects.slice(0, 8).map((o, idx) => ({
    id: idx + 1,
    label: `OBJ #${idx + 1}`,
    ...o,
  }));

  // Pack contiguous Float32Arrays for Three.js BufferGeometry
  // Add a subtle shadow-skirt for foreground points so elevated objects look solid from oblique angles
  const totalPts = validCount + fgCount;
  const positions = new Float32Array(totalPts * 3);
  const colors = new Float32Array(totalPts * 3);
  let ptr = 0;

  for (let i = 0; i < gridN; i++) {
    if (!valid[i]) continue;
    const isFg = fg[i] === 1;
    positions[ptr] = pxX[i];
    positions[ptr + 1] = pxY[i];
    positions[ptr + 2] = pxZ[i];

    // Boost slight contrast on foreground objects while keeping tabletop natural
    const boost = isFg ? 1.08 : 0.92;
    colors[ptr] = clamp((pxR[i] / 255) * boost, 0, 1);
    colors[ptr + 1] = clamp((pxG[i] / 255) * boost, 0, 1);
    colors[ptr + 2] = clamp((pxB[i] / 255) * boost, 0, 1);
    ptr += 3;

    // For foreground object points, add a mid-height skirt point so 3D volume reads cleanly from side views
    if (isFg) {
      positions[ptr] = pxX[i];
      positions[ptr + 1] = pxY[i];
      positions[ptr + 2] = tableZ + (pxZ[i] - tableZ) * 0.45;
      colors[ptr] = clamp((pxR[i] / 255) * 0.80, 0, 1);
      colors[ptr + 1] = clamp((pxG[i] / 255) * 0.80, 0, 1);
      colors[ptr + 2] = clamp((pxB[i] / 255) * 0.80, 0, 1);
      ptr += 3;
    }
  }

  // Camera frustum corners projected to depth=0.34m along camera rays (in URDF coords)
  const camOrigin = [T[3], T[7], T[11]];
  const cornerPixels = [
    [0, 0],
    [width - 1, 0],
    [width - 1, height - 1],
    [0, height - 1],
  ];
  const frustumDepth = 0.28;
  const frustumCorners = cornerPixels.map(([u, v]) => {
    const cx3 = ((u - intr.cx) / intr.fx) * frustumDepth;
    const cy3 = ((v - intr.cy) / intr.fy) * frustumDepth;
    const cz3 = frustumDepth;
    return [
      T[0] * cx3 + T[1] * cy3 + T[2] * cz3 + T[3],
      T[4] * cx3 + T[5] * cy3 + T[6] * cz3 + T[7],
      T[8] * cx3 + T[9] * cy3 + T[10] * cz3 + T[11],
    ];
  });

  return {
    positions: positions.subarray(0, ptr),
    colors: colors.subarray(0, ptr),
    pointCount: ptr / 3,
    foregroundCount: fgCount,
    objects,
    cameraOrigin: camOrigin,
    frustumCorners,
    tableColor: [tableR, tableG, tableB],
  };
}
