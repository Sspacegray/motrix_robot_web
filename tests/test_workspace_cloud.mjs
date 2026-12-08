import test from "node:test";
import assert from "node:assert/strict";
import { intersectPixelWithPlane, projectCameraToWorkspaceCloud } from "../frontend/js/workspace-cloud.js";

const CALIB = {
  T_urdf_cam: [
    0.0445721499, -0.9228290988, 0.3826222382, 0.0670441695,
    -0.9989983576, -0.0432506150, 0.0120692116, 0.0056091939,
    0.0054407519, -0.3827756411, -0.9238263951, 0.7683316509,
    0, 0, 0, 1,
  ],
  intrinsics: { fx: 605, fy: 605, cx: 320, cy: 240, width: 640, height: 480 },
  table_z: 0.0,
  workspace_bounds: { x_min: 0.12, x_max: 0.67, y_min: -0.46, y_max: 0.46, z_min: -0.01, z_max: 0.35 },
};

test("intersectPixelWithPlane projects cam_head center onto tabletop in front of Piper arms", () => {
  const hit = intersectPixelWithPlane(320, 240, CALIB.T_urdf_cam, CALIB.intrinsics, 0.0);
  assert.ok(hit, "center ray should hit tabletop");
  assert.ok(hit.x > 0.30 && hit.x < 0.46, `expected x near 0.38m, got ${hit.x}`);
  assert.ok(Math.abs(hit.y) < 0.08, `expected y near 0, got ${hit.y}`);
  assert.equal(hit.z, 0.0);
});

test("projectCameraToWorkspaceCloud reconstructs RGB point cloud and detects 2 tabletop objects", () => {
  const width = 320;
  const height = 240;
  const rgba = new Uint8ClampedArray(width * height * 4);
  // White lab tabletop background
  for (let i = 0; i < width * height; i++) {
    rgba[i * 4] = 228;
    rgba[i * 4 + 1] = 228;
    rgba[i * 4 + 2] = 226;
    rgba[i * 4 + 3] = 255;
  }
  // Place two distinct dark/colored tabletop objects in the middle of the frame
  for (let y = 95; y < 140; y++) {
    for (let x = 90; x < 130; x++) {
      const idx = (y * width + x) * 4;
      rgba[idx] = 35;
      rgba[idx + 1] = 40;
      rgba[idx + 2] = 48;
    }
    for (let x = 190; x < 235; x++) {
      const idx = (y * width + x) * 4;
      rgba[idx] = 190;
      rgba[idx + 1] = 45;
      rgba[idx + 2] = 45;
    }
  }

  const cloud = projectCameraToWorkspaceCloud({
    rgba,
    width,
    height,
    calibration: CALIB,
    stride: 2,
  });

  assert.ok(cloud.pointCount > 4000, `expected >4000 points, got ${cloud.pointCount}`);
  assert.ok(cloud.foregroundCount > 400, `expected >400 foreground object points, got ${cloud.foregroundCount}`);
  assert.equal(cloud.objects.length, 2, `expected 2 detected tabletop objects, got ${cloud.objects.length}`);
  for (const obj of cloud.objects) {
    assert.ok(obj.center[0] > 0.25 && obj.center[0] < 0.55, `object x in front of arms: ${obj.center[0]}`);
    assert.ok(obj.max[2] > 0.02, `object has 3D elevation > 2cm: ${obj.max[2]}`);
  }
  assert.equal(cloud.frustumCorners.length, 4);
});
