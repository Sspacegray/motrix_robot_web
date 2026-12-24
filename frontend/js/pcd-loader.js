// Pure offline binary/ASCII PCL .pcd parser & colorizer. Zero API or network imports.

export const RECORDED_PCD_SOURCE = "recorded_lidar_pcd";
export const RECORDED_PCD_LABEL = "真实 R1 Pro LiDAR SLAM 3D 点云 (r1pro_20260918 · 离线静态建图，非实时扫描)";

export function parsePcdBuffer(buffer) {
  const bytes = buffer instanceof Uint8Array ? buffer : new Uint8Array(buffer);
  // Locate header end ("\nDATA binary\n" or "\nDATA ascii\n")
  let headerEnd = -1;
  let lineStart = 0;
  const headerLines = [];
  for (let i = 0; i < Math.min(bytes.length, 4096); i++) {
    if (bytes[i] === 0x0a) {
      let end = i;
      if (end > lineStart && bytes[end - 1] === 0x0d) end--;
      const line = String.fromCharCode(...bytes.subarray(lineStart, end)).trim();
      headerLines.push(line);
      lineStart = i + 1;
      if (line.startsWith("DATA ")) {
        headerEnd = i + 1;
        break;
      }
    }
  }
  if (headerEnd < 0) throw new Error("Invalid PCD header: missing DATA line");

  const meta = {};
  for (const line of headerLines) {
    if (!line || line.startsWith("#")) continue;
    const sp = line.indexOf(" ");
    if (sp > 0) meta[line.slice(0, sp).toUpperCase()] = line.slice(sp + 1).trim();
  }

  const fields = (meta.FIELDS || "").split(/\s+/).filter(Boolean);
  const sizes = (meta.SIZE || "").split(/\s+/).map(Number);
  const types = (meta.TYPE || "").split(/\s+/);
  const counts = (meta.COUNT || fields.map(() => "1").join(" ")).split(/\s+/).map(Number);
  const totalPoints = parseInt(meta.POINTS || meta.WIDTH || "0", 10);
  const dataMode = (meta.DATA || "").toLowerCase();

  const xIdx = fields.indexOf("x");
  const yIdx = fields.indexOf("y");
  const zIdx = fields.indexOf("z");
  const iIdx = fields.indexOf("intensity");
  if (xIdx < 0 || yIdx < 0 || zIdx < 0) throw new Error("PCD missing x/y/z fields");

  const offsets = [];
  let stride = 0;
  for (let f = 0; f < fields.length; f++) {
    offsets.push(stride);
    stride += (sizes[f] || 4) * (counts[f] || 1);
  }

  const positions = new Float32Array(totalPoints * 3);
  const intensities = new Float32Array(totalPoints);
  let valid = 0;
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  let minI = Infinity, maxI = -Infinity;

  if (dataMode === "binary") {
    const view = new DataView(bytes.buffer, bytes.byteOffset + headerEnd, bytes.byteLength - headerEnd);
    const maxPts = Math.min(totalPoints, Math.floor(view.byteLength / stride));
    const xOff = offsets[xIdx], yOff = offsets[yIdx], zOff = offsets[zIdx];
    const iOff = iIdx >= 0 ? offsets[iIdx] : -1;
    const iType = iIdx >= 0 ? types[iIdx] : "";
    const iSize = iIdx >= 0 ? sizes[iIdx] : 4;

    for (let p = 0; p < maxPts; p++) {
      const base = p * stride;
      const x = view.getFloat32(base + xOff, true);
      const y = view.getFloat32(base + yOff, true);
      const z = view.getFloat32(base + zOff, true);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      let inten = 0;
      if (iOff >= 0) {
        if (iType === "F" && iSize === 4) inten = view.getFloat32(base + iOff, true);
        else if (iType === "U" && iSize === 1) inten = view.getUint8(base + iOff);
        else if (iType === "U" && iSize === 2) inten = view.getUint16(base + iOff, true);
        if (!Number.isFinite(inten)) inten = 0;
      }
      const o = valid * 3;
      positions[o] = x;
      positions[o + 1] = y;
      positions[o + 2] = z;
      intensities[valid] = inten;
      valid++;
      if (x < minX) minX = x; if (x > maxX) maxX = x;
      if (y < minY) minY = y; if (y > maxY) maxY = y;
      if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
      if (inten < minI) minI = inten; if (inten > maxI) maxI = inten;
    }
  } else if (dataMode === "ascii") {
    const text = new TextDecoder("ascii").decode(bytes.subarray(headerEnd));
    for (const rawLine of text.split(/\r?\n/)) {
      const line = rawLine.trim();
      if (!line) continue;
      const parts = line.split(/\s+/);
      const x = Number(parts[xIdx]), y = Number(parts[yIdx]), z = Number(parts[zIdx]);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      const inten = iIdx >= 0 ? (Number(parts[iIdx]) || 0) : 0;
      if (valid >= totalPoints) break;
      const o = valid * 3;
      positions[o] = x;
      positions[o + 1] = y;
      positions[o + 2] = z;
      intensities[valid] = inten;
      valid++;
      if (x < minX) minX = x; if (x > maxX) maxX = x;
      if (y < minY) minY = y; if (y > maxY) maxY = y;
      if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
      if (inten < minI) minI = inten; if (inten > maxI) maxI = inten;
    }
  } else {
    throw new Error(`Unsupported PCD DATA encoding: ${dataMode}`);
  }

  return {
    positions: valid === totalPoints ? positions : positions.subarray(0, valid * 3),
    intensities: valid === totalPoints ? intensities : intensities.subarray(0, valid),
    count: valid,
    fields,
    hasIntensity: iIdx >= 0 && maxI > minI,
    bounds: { minX, maxX, minY, maxY, minZ, maxZ, minI, maxI },
  };
}

function elevationColor(t) {
  // Smooth high-contrast engineering elevation ramp: slate-blue -> cyan -> emerald -> amber -> coral
  const c = Math.max(0, Math.min(1, t));
  if (c < 0.25) {
    const u = c / 0.25;
    return [0.22 + 0.04 * u, 0.34 + 0.32 * u, 0.56 + 0.26 * u];
  }
  if (c < 0.55) {
    const u = (c - 0.25) / 0.30;
    return [0.26 - 0.12 * u, 0.66 + 0.20 * u, 0.82 - 0.16 * u];
  }
  if (c < 0.82) {
    const u = (c - 0.55) / 0.27;
    return [0.14 + 0.78 * u, 0.86 - 0.14 * u, 0.66 - 0.48 * u];
  }
  const u = (c - 0.82) / 0.18;
  return [0.92 + 0.06 * u, 0.72 - 0.36 * u, 0.18 + 0.12 * u];
}

function intensityColor(t) {
  const c = Math.max(0, Math.min(1, t));
  return [0.15 + 0.85 * Math.pow(c, 0.7), 0.30 + 0.68 * c, 0.52 + 0.44 * (1 - Math.abs(c - 0.45))];
}

// Helper: fast O(W*H) separable Chebyshev/box dilation on a 2D Uint8Array mask.
function dilateMask2D(src, w, h, radPx) {
  const n = w * h;
  const horiz = new Uint8Array(n);
  const out = new Uint8Array(n);
  const r = Math.max(1, radPx);
  for (let y = 0; y < h; y++) {
    const row = y * w;
    let run = 0;
    for (let x = 0; x < w; x++) {
      if (src[row + x]) run = r + 1;
      else if (run > 0) run--;
      if (run > 0) horiz[row + x] = 1;
    }
    run = 0;
    for (let x = w - 1; x >= 0; x--) {
      if (src[row + x]) run = r + 1;
      else if (run > 0) run--;
      if (run > 0) horiz[row + x] = 1;
    }
  }
  for (let x = 0; x < w; x++) {
    let run = 0;
    for (let y = 0; y < h; y++) {
      const idx = y * w + x;
      if (horiz[idx]) run = r + 1;
      else if (run > 0) run--;
      if (run > 0) out[idx] = 1;
    }
    run = 0;
    for (let y = h - 1; y >= 0; y--) {
      const idx = y * w + x;
      if (horiz[idx]) run = r + 1;
      else if (run > 0) run--;
      if (run > 0) out[idx] = 1;
    }
  }
  return out;
}

// Static-Preserving 3D Dynamic-Obstacle / Walking-Ghost Filter (zero API / network imports):
// Key physical principle (Occlusion-Shadow + Wall-Skin Conservation):
//   - Static obstacles (walls, desks, workstations, cabinets, racks, far walls) persistently block
//     LiDAR rays -> their 3D connected component ALWAYS retains 2D occupied legs/edges and/or 2D
//     unknown occlusion shadow (or hugs a wall face as a dense surface overhang).
//   - Walking pedestrians / moving carts are transient -> once they move on, subsequent LiDAR scans
//     carve 92-100% of their footprint to 2D FREE with ~0% occlusion shadow, leaving only detached
//     corridor ghosts.
//   - When no aligned 2D map is supplied, falls back strictly to conservative isolated sparse-speckle
//     pruning so standalone static furniture, tables, and far walls are NEVER deleted.
export function filterDynamicObstacles3D(parsed, {
  obsMinH = 0.16,
  obsMaxH = 2.02,
  colRes = 0.14,
  zFloor: explicitZFloor = null,
  aligned2dGrid = null,
  mapYaml = null,
  wallTightMarginM = 0.14,
  wallNearMarginM = 0.28,
} = {}) {
  if (!parsed || !parsed.count || !parsed.positions) return parsed;
  const pos = parsed.positions;
  const inten = parsed.intensities;
  const rgbIn = parsed.rgb || null;
  const n = parsed.count;
  const b = parsed.bounds;

  // Estimate dominant ground floor Z from low points (use explicit floorZ if provided, e.g. G1 z≈-0.82m)
  let zFloor = Number.isFinite(explicitZFloor) ? explicitZFloor : Math.max(-0.5, Math.min(0.15, b.minZ));
  if (!Number.isFinite(explicitZFloor)) {
    const zBins = new Int32Array(220); // -0.75..0.35 in 5mm bins
    let zCnt = 0;
    const sampleStride = n > 200000 ? 4 : 1;
    for (let i = 0; i < n; i += sampleStride) {
      const z = pos[i * 3 + 2];
      if (z > -0.75 && z < 0.35) {
        const bi = Math.max(0, Math.min(219, Math.floor((z + 0.75) * 200)));
        zBins[bi]++;
        zCnt++;
      }
    }
    if (zCnt > 0) {
      let acc = 0;
      const half = zCnt >> 1;
      for (let bi = 0; bi < 220; bi++) {
        acc += zBins[bi];
        if (acc >= half) {
          zFloor = -0.75 + (bi + 0.5) / 200;
          break;
        }
      }
    }
  }

  // Build 3D XY obstacle column statistics for points in [zFloor + obsMinH, zFloor + obsMaxH]
  const ox = b.minX - 0.5;
  const oy = b.minY - 0.5;
  const spanX = Math.max(1.0, b.maxX - b.minX + 1.0);
  const spanY = Math.max(1.0, b.maxY - b.minY + 1.0);
  let res = Math.max(0.08, colRes);
  if (Math.max(spanX, spanY) / res > 420) res = Math.max(spanX, spanY) / 420;
  const w = Math.max(8, Math.ceil(spanX / res));
  const h = Math.max(8, Math.ceil(spanY / res));
  const cells = w * h;
  const inv = 1.0 / res;

  const colCnt = new Uint16Array(cells);
  const colMinZ = new Float32Array(cells).fill(99);
  const colMaxZ = new Float32Array(cells).fill(-99);

  // Prepare aligned 2D occupancy masks (physicalCls ignores software virtual walls)
  let has2d = false;
  let g2w = 0, g2h = 0, g2res = 0.05, g2ox = 0, g2oy = 0;
  let pCls = null;
  let occTight = null;
  let occNear = null;
  if (aligned2dGrid && mapYaml && Array.isArray(mapYaml.origin)) {
    g2w = aligned2dGrid.width;
    g2h = aligned2dGrid.height;
    g2res = Math.max(1e-4, Number(mapYaml.resolution) || aligned2dGrid.resolution || 0.05);
    g2ox = Number(mapYaml.origin[0]) || 0;
    g2oy = Number(mapYaml.origin[1]) || 0;
    const rawCls = aligned2dGrid.physicalCls || aligned2dGrid.cls;
    if (rawCls && rawCls.length === g2w * g2h) {
      has2d = true;
      pCls = rawCls;
      const occBin = new Uint8Array(g2w * g2h);
      for (let i = 0; i < g2w * g2h; i++) {
        if (pCls[i] === 2) occBin[i] = 1;
      }
      occTight = dilateMask2D(occBin, g2w, g2h, Math.max(1, Math.round(wallTightMarginM / g2res)));
      occNear = dilateMask2D(occBin, g2w, g2h, Math.max(2, Math.round(wallNearMarginM / g2res)));
    }
  }

  const cOcc = has2d ? new Uint16Array(cells) : null;
  const cNear = has2d ? new Uint16Array(cells) : null;
  const cUnk = has2d ? new Uint16Array(cells) : null;
  const cFree = has2d ? new Uint16Array(cells) : null;

  for (let i = 0; i < n; i++) {
    const o = i * 3;
    const z = pos[o + 2];
    const rh = z - zFloor;
    if (rh < obsMinH || rh > obsMaxH) continue;
    const x = pos[o];
    const y = pos[o + 1];
    const gx = Math.floor((x - ox) * inv);
    const gy = Math.floor((y - oy) * inv);
    if (gx < 0 || gx >= w || gy < 0 || gy >= h) continue;
    const idx = gy * w + gx;
    if (colCnt[idx] < 65535) colCnt[idx]++;
    if (rh < colMinZ[idx]) colMinZ[idx] = rh;
    if (rh > colMaxZ[idx]) colMaxZ[idx] = rh;

    if (has2d) {
      const px = Math.floor((x - g2ox) / g2res);
      const py = Math.floor(g2h - (y - g2oy) / g2res);
      if (px >= 0 && px < g2w && py >= 0 && py < g2h) {
        const pi = py * g2w + px;
        if (occTight[pi]) {
          if (cOcc[idx] < 65535) cOcc[idx]++;
        } else if (pCls[pi] === 0) {
          if (cUnk[idx] < 65535) cUnk[idx]++;
        } else if (pCls[pi] === 1) {
          if (cFree[idx] < 65535) cFree[idx]++;
        }
        if (occNear[pi] && cNear[idx] < 65535) cNear[idx]++;
      }
    }
  }

  const dynCell = new Uint8Array(cells);
  const protectedStatic = new Uint8Array(cells);
  const vis = new Uint8Array(cells);
  const q = new Int32Array(cells);
  const n8 = [-1, 1, -w, w, -w - 1, -w + 1, w - 1, w + 1];
  let prunedBlobs = 0;
  let carvedByFreeSpace = 0;

  // Stage A (when 2D ray-carved occupancy map is available):
  // Connected-component Occlusion-Shadow + Wall-Skin + Overhang analysis on non-wall cells.
  if (has2d) {
    const cand = new Uint8Array(cells);
    for (let i = 0; i < cells; i++) {
      if (colCnt[i] === 0) continue;
      if (cOcc[i] > 0) {
        protectedStatic[i] = 1;
        continue; // Strict physical wall/furniture edge
      }
      if (cNear[i] > 0 && colCnt[i] >= 14) {
        protectedStatic[i] = 1;
        continue; // Dense static wall/counter/table overhang
      }
      cand[i] = 1;
    }

    for (let i = 0; i < cells; i++) {
      if (!cand[i] || vis[i]) continue;
      let hd = 0;
      let tl = 0;
      q[tl++] = i;
      vis[i] = 1;
      let totPts = 0;
      let unkPts = 0;
      let freePts = 0;
      let nearCells = 0;
      let maxCol = 0;
      while (hd < tl) {
        const cur = q[hd++];
        const cc = colCnt[cur];
        totPts += cc;
        unkPts += cUnk[cur];
        freePts += cFree[cur];
        if (cNear[cur] > 0) nearCells++;
        if (cc > maxCol) maxCol = cc;
        const cx = cur % w;
        const cy = (cur - cx) / w;
        if (cx === 0 || cx === w - 1 || cy === 0 || cy === h - 1) continue;
        for (let d = 0; d < 8; d++) {
          const ni = cur + n8[d];
          if (cand[ni] && !vis[ni]) {
            vis[ni] = 1;
            q[tl++] = ni;
          }
        }
      }

      const fUnk = unkPts / Math.max(1, totPts);
      const fFree = freePts / Math.max(1, totPts);
      const fNear = nearCells / Math.max(1, tl);
      const meanCol = totPts / Math.max(1, tl);

      // Rule 1: Any real 2D occlusion shadow -> static desk / cabinet / ramp / inner room!
      // Rule 2: Thin wall/furniture skin plastered onto 2D OCC -> protect static structure!
      // Rule 3: Massive ultra-dense static overhang/counter without shadow -> protect!
      if (fUnk >= 0.04 || fNear >= 0.55 || (maxCol >= 55 && meanCol >= 22 && totPts >= 900)) {
        for (let k = 0; k < tl; k++) protectedStatic[q[k]] = 1;
        continue;
      }
      // Rule 4: Component sits >= 92% inside ray-carved 2D FREE space with ~0 occlusion shadow -> dynamic ghost!
      if (fFree >= 0.92) {
        prunedBlobs++;
        for (let k = 0; k < tl; k++) dynCell[q[k]] = 1;
      } else {
        for (let k = 0; k < tl; k++) protectedStatic[q[k]] = 1;
      }
    }
  }

  // Stage B: Conservative Pure-3D Isolated Floating Sparse-Speckle Pruner
  // Runs over whole remaining 3D components (never slicing fringes off Stage-A protected static objects!).
  vis.fill(0);
  for (let i = 0; i < cells; i++) {
    if (colCnt[i] === 0 || dynCell[i] || vis[i]) continue;
    let hd = 0;
    let tl = 0;
    q[tl++] = i;
    vis[i] = 1;
    let totPts = 0;
    let maxCol = 0;
    let minZ = 99;
    let touchesProtected = false;
    let touchesEdge = false;
    while (hd < tl) {
      const cur = q[hd++];
      const cc = colCnt[cur];
      totPts += cc;
      if (cc > maxCol) maxCol = cc;
      if (colMinZ[cur] < minZ) minZ = colMinZ[cur];
      if (protectedStatic[cur] || (has2d && (cOcc[cur] > 0 || cNear[cur] > 0 || cUnk[cur] > 0))) {
        touchesProtected = true;
      }
      const cx = cur % w;
      const cy = (cur - cx) / w;
      if (cx === 0 || cx === w - 1 || cy === 0 || cy === h - 1) {
        touchesEdge = true;
        continue;
      }
      for (let d = 0; d < 8; d++) {
        const ni = cur + n8[d];
        if (colCnt[ni] > 0 && !dynCell[ni] && !vis[ni]) {
          vis[ni] = 1;
          q[tl++] = ni;
        }
      }
    }
    const meanCol = totPts / Math.max(1, tl);
    if (!touchesProtected && !touchesEdge && tl <= 10 && totPts <= 45 && maxCol <= 6 && meanCol <= 3.5 && (minZ >= 0.28 || totPts <= 15)) {
      prunedBlobs++;
      for (let k = 0; k < tl; k++) dynCell[q[k]] = 1;
    }
  }

  // Pass 2: filter points cleanly into compact Float32Arrays
  const keepFlags = new Uint8Array(n);
  let kept = 0;
  let dynamicRemoved = 0;

  for (let i = 0; i < n; i++) {
    const o = i * 3;
    const x = pos[o];
    const y = pos[o + 1];
    const z = pos[o + 2];
    const rh = z - zFloor;
    let isDynamic = false;

    if (rh >= obsMinH && rh <= obsMaxH) {
      const gx = Math.floor((x - ox) * inv);
      const gy = Math.floor((y - oy) * inv);
      if (gx >= 0 && gx < w && gy >= 0 && gy < h && dynCell[gy * w + gx]) {
        isDynamic = true;
        if (has2d && cFree[gy * w + gx] > 0) carvedByFreeSpace++;
      }
    }

    if (isDynamic) {
      dynamicRemoved++;
    } else {
      keepFlags[i] = 1;
      kept++;
    }
  }

  const outPos = new Float32Array(kept * 3);
  const outInt = new Float32Array(kept);
  const outRgb = rgbIn ? new Uint8Array(kept * 3) : null;
  let k = 0;
  for (let i = 0; i < n; i++) {
    if (!keepFlags[i]) continue;
    const srcO = i * 3;
    const dstO = k * 3;
    outPos[dstO] = pos[srcO];
    outPos[dstO + 1] = pos[srcO + 1];
    outPos[dstO + 2] = pos[srcO + 2];
    outInt[k] = inten ? inten[i] : 0;
    if (outRgb && srcO + 2 < rgbIn.length) {
      outRgb[dstO] = rgbIn[srcO];
      outRgb[dstO + 1] = rgbIn[srcO + 1];
      outRgb[dstO + 2] = rgbIn[srcO + 2];
    }
    k++;
  }

  return {
    positions: outPos,
    intensities: outInt,
    rgb: outRgb,
    count: kept,
    rawCount: n,
    fields: parsed.fields,
    hasIntensity: parsed.hasIntensity,
    bounds: parsed.bounds,
    dynamicRemoved,
    prunedBlobs,
    carvedByFreeSpace,
  };
}

function buildLocalGroundField(positions, count, bounds, tileRes = 0.5) {
  let zSum = 0;
  let zCnt = 0;
  const stride = count > 200000 ? 4 : 1;
  for (let i = 0; i < count; i += stride) {
    const z = positions[i * 3 + 2];
    if (z > -0.75 && z < 0.35) {
      zSum += z;
      zCnt++;
    }
  }
  const defaultFloorZ = zCnt > 0 ? zSum / zCnt : Math.max(-0.5, Math.min(0.15, bounds.minZ));
  const ox = bounds.minX - 0.5;
  const oy = bounds.minY - 0.5;
  const spanX = Math.max(1.0, bounds.maxX - bounds.minX + 1.0);
  const spanY = Math.max(1.0, bounds.maxY - bounds.minY + 1.0);
  const res = Math.max(0.25, tileRes);
  const w = Math.max(4, Math.ceil(spanX / res));
  const h = Math.max(4, Math.ceil(spanY / res));
  const inv = 1.0 / res;
  const n = w * h;

  const sumZ = new Float32Array(n);
  const cntZ = new Uint16Array(n);
  // Reject sub-floor mirror reflections (< defaultFloorZ - 0.18) when estimating real floor surface!
  const zLo = defaultFloorZ - 0.18;
  const zHi = defaultFloorZ + 0.32;

  for (let i = 0; i < count; i++) {
    const o = i * 3;
    const z = positions[o + 2];
    if (z < zLo || z > zHi) continue;
    const gx = Math.floor((positions[o] - ox) * inv);
    const gy = Math.floor((positions[o + 1] - oy) * inv);
    if (gx < 0 || gx >= w || gy < 0 || gy >= h) continue;
    const idx = gy * w + gx;
    if (cntZ[idx] < 65535) {
      sumZ[idx] += z;
      cntZ[idx]++;
    }
  }

  // Smooth & fill empty tiles from 3x3 valid neighbors for tilt-adaptive ground plane
  const floorZ = new Float32Array(n);
  for (let y = 0; y < h; y++) {
    const row = y * w;
    for (let x = 0; x < w; x++) {
      const idx = row + x;
      if (cntZ[idx] > 0) {
        floorZ[idx] = Math.max(defaultFloorZ - 0.08, sumZ[idx] / cntZ[idx]);
        continue;
      }
      let sum = 0;
      let cnt = 0;
      for (let dy = -1; dy <= 1; dy++) {
        const ny = y + dy;
        if (ny < 0 || ny >= h) continue;
        const nr = ny * w;
        for (let dx = -1; dx <= 1; dx++) {
          const nx = x + dx;
          if (nx < 0 || nx >= w) continue;
          const ni = nr + nx;
          if (cntZ[ni] > 0) {
            sum += sumZ[ni] / cntZ[ni];
            cnt++;
          }
        }
      }
      floorZ[idx] = cnt > 0 ? Math.max(defaultFloorZ - 0.08, sum / cnt) : defaultFloorZ;
    }
  }

  return { ox, oy, inv, w, h, floorZ, defaultFloorZ };
}

export function buildColoredPcdCloud(parsed, {
  colorMode = "height",
  zMin = -1.0,
  zMax = 2.6,
  hideGround = false,
  groundMargin = 0.22,
  label = RECORDED_PCD_LABEL,
} = {}) {
  const srcPos = parsed.positions;
  const srcInt = parsed.intensities;
  const n = parsed.count;
  const b = parsed.bounds;
  const groundField = hideGround ? buildLocalGroundField(srcPos, n, b, 0.5) : null;
  const zBase = hideGround
    ? (groundField.defaultFloorZ + groundMargin)
    : Math.max(zMin, b.minZ);
  const zSpan = Math.max(0.25, Math.min(zMax, b.maxZ) - zBase);
  const iSpan = Math.max(1e-3, (b.maxI || 1) - (b.minI || 0));

  const keepMask = new Uint8Array(n);
  let kept = 0;
  let groundRemoved = 0;
  for (let i = 0; i < n; i++) {
    const idx = i * 3;
    const z = srcPos[idx + 2];
    if (z < zMin || z > zMax) continue;
    if (groundField) {
      const gx = Math.floor((srcPos[idx] - groundField.ox) * groundField.inv);
      const gy = Math.floor((srcPos[idx + 1] - groundField.oy) * groundField.inv);
      const localFloor = (gx >= 0 && gx < groundField.w && gy >= 0 && gy < groundField.h)
        ? groundField.floorZ[gy * groundField.w + gx]
        : groundField.defaultFloorZ;
      if (z < localFloor + groundMargin) {
        groundRemoved++;
        continue;
      }
    }
    keepMask[i] = 1;
    kept++;
  }

  const positions = new Float32Array(kept * 3);
  const colors = new Float32Array(kept * 3);
  let out = 0;

  for (let i = 0; i < n; i++) {
    if (!keepMask[i]) continue;
    const idx = i * 3;
    const z = srcPos[idx + 2];
    const o = out * 3;
    positions[o] = srcPos[idx];
    positions[o + 1] = srcPos[idx + 1];
    positions[o + 2] = z;

    let r, g, bl;
    if (colorMode === "intensity" && parsed.hasIntensity) {
      const t = Math.min(1, Math.max(0, (srcInt[i] - b.minI) / Math.min(iSpan, 120)));
      [r, g, bl] = intensityColor(t);
    } else if (colorMode === "semantic") {
      if (z < 0.18) {
        r = 0.38; g = 0.46; bl = 0.56; // Traversable ground
      } else if (z <= 2.1) {
        r = 0.14; g = 0.80; bl = 0.72; // Walls & obstacles
      } else {
        r = 0.94; g = 0.65; bl = 0.24; // Ceiling / overhead
      }
    } else {
      [r, g, bl] = elevationColor((z - zBase) / zSpan);
    }
    colors[o] = r;
    colors[o + 1] = g;
    colors[o + 2] = bl;
    out++;
  }

  return {
    positions,
    colors,
    count: kept,
    totalCount: parsed.rawCount || n,
    dynamicRemoved: parsed.dynamicRemoved || 0,
    groundRemoved,
    source: RECORDED_PCD_SOURCE,
    live: false,
    bounds: b,
    label,
  };
}
