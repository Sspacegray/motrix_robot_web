// Step 2 R1 Pro Web Parity UI contract checks (pure static inspection, zero network/hardware).
import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

test("Actions tab wires 12 R1 Pro code_workflows panel with dry-run, live confirm & lease-free stop", async () => {
  const actions = await readFile(new URL("../frontend/js/tabs/actions.js", import.meta.url), "utf8");
  assert.match(actions, /data-sub="code_workflows"/);
  assert.match(actions, /id="subViewCodeWorkflows"/);
  assert.match(actions, /api\.listCodeWorkflows\(\)/);
  assert.match(actions, /api\.controlCodeWorkflow\("run"/);
  assert.match(actions, /api\.controlCodeWorkflow\("stop"/);
  assert.match(actions, /api\.controlCodeWorkflow\("reload"/);
  assert.match(actions, /run-code-wf-dry/);
  assert.match(actions, /run-code-wf-live/);
});

test("Diagnostics tab provides unified pc10 / Edge / ROS2 probe & default-readonly registration wizard", async () => {
  const diag = await readFile(new URL("../frontend/js/tabs/diagnostics.js", import.meta.url), "utf8");
  assert.match(diag, /id="diagR1ProUrl"/);
  assert.match(diag, /id="diagR1ProReadonly" checked/);
  assert.match(diag, /id="btnDiagR1ProProbe"/);
  assert.match(diag, /id="btnDiagR1ProRegister"/);
  assert.match(diag, /id="btnDiagCopyLiveYaml"/);
  assert.match(diag, /id="btnDiagEdgeProbe"/);
  assert.match(diag, /id="btnDiagEdgeRegister"/);
  assert.match(diag, /id="btnDiagRos2Probe"/);
  assert.match(diag, /t\.topic \|\| t\.name/);
});

test("Perception, Navigation and Policy tabs wire MJPEG, reregister, ArUco fine, clear costmap & VLA/Edge controls", async () => {
  const perc = await readFile(new URL("../frontend/js/tabs/perception.js", import.meta.url), "utf8");
  const nav = await readFile(new URL("../frontend/js/tabs/navigation.js", import.meta.url), "utf8");
  const pol = await readFile(new URL("../frontend/js/tabs/policy.js", import.meta.url), "utf8");
  assert.match(perc, /id="btnToggleMjpegStream"/);
  assert.match(perc, /\/mjpeg\?_t=/);
  assert.match(perc, /id="btnReregister6D"/);
  assert.match(perc, /id="btnArucoStartFine"/);
  assert.match(perc, /id="btnArucoStopFine"/);
  assert.match(nav, /id="navClearCostmapBtn"/);
  assert.match(nav, /api\.clearGlobalCostmap\(\)/);
  assert.match(pol, /id="btnVlaConnect"/);
  assert.match(pol, /id="btnEdgeResetSafeStop"/);
});

test("Imported custom robots can be removed from quick pills, topbar and Diagnostics", async () => {
  const html = await readFile(new URL("../frontend/index.html", import.meta.url), "utf8");
  const joints = await readFile(new URL("../frontend/js/tabs/joints.js", import.meta.url), "utf8");
  const diag = await readFile(new URL("../frontend/js/tabs/diagnostics.js", import.meta.url), "utf8");
  assert.match(html, /id="btnRemoveActiveCustomRobot"/);
  assert.match(joints, /data-del-robot/);
  assert.match(joints, /api\.deleteCustomRobot/);
  assert.match(diag, /c\.is_custom/);
});

test("Live /map pull, FoundationPose asset selector, EE axial step & control_profile switcher are wired", async () => {
  const nav = await readFile(new URL("../frontend/js/tabs/navigation.js", import.meta.url), "utf8");
  const perc = await readFile(new URL("../frontend/js/tabs/perception.js", import.meta.url), "utf8");
  const joints = await readFile(new URL("../frontend/js/tabs/joints.js", import.meta.url), "utf8");
  const diag = await readFile(new URL("../frontend/js/tabs/diagnostics.js", import.meta.url), "utf8");
  assert.match(nav, /id="navFetchLiveMapBtn"/);
  assert.match(nav, /api\.fetchLiveNavMap\(\)/);
  assert.match(perc, /id="fpAssetSelect"/);
  assert.match(perc, /id="btnMatchFpAsset"/);
  assert.match(perc, /api\.matchPerceptionAssets/);
  assert.match(joints, /id="btnEeAxialNeg"/);
  assert.match(joints, /id="btnEeAxialPos"/);
  assert.match(joints, /id="btnEeAxialStop"/);
  assert.match(diag, /id="diagControlProfileSelect"/);
  assert.match(diag, /id="btnDiagSwitchProfile"/);
});

test("Head 3D pointcloud, VLA dataset/MCAP browser & pc10 native actions/sequences passthrough are wired", async () => {
  const apiJs = await readFile(new URL("../frontend/js/api.js", import.meta.url), "utf8");
  const perc = await readFile(new URL("../frontend/js/tabs/perception.js", import.meta.url), "utf8");
  const pol = await readFile(new URL("../frontend/js/tabs/policy.js", import.meta.url), "utf8");
  const acts = await readFile(new URL("../frontend/js/tabs/actions.js", import.meta.url), "utf8");

  assert.match(apiJs, /fetchHeadPointcloud\(/);
  assert.match(apiJs, /getPc10NativeLibrary\(/);
  assert.match(apiJs, /controlPc10NativeAction\(/);
  assert.match(apiJs, /controlPc10NativeSequence\(/);

  assert.match(perc, /id="headPcdCanvas"/);
  assert.match(perc, /id="btnFetchHeadPcd"/);
  assert.match(perc, /api\.fetchHeadPointcloud\(\)/);

  assert.match(pol, /id="vlaDatasetPath"/);
  assert.match(pol, /id="btnVlaScanDatasets"/);
  assert.match(pol, /id="btnVlaMcapChannels"/);
  assert.match(pol, /id="btnVlaMcapDryRun"/);
  assert.match(pol, /id="btnVlaLoadEpisode"/);
  assert.match(pol, /id="btnVlaLoadFrame"/);
  assert.match(pol, /id="btnVlaEvalResult"/);
  assert.match(pol, /id="vlaConfirmRealChk"/);
  assert.match(pol, /id="btnVlaEvalExecute"/);
  assert.match(pol, /id="btnVlaRawPlayback"/);
  assert.match(pol, /id="btnVlaExecStop"/);

  assert.match(acts, /id="btnNativeRefresh"/);
  assert.match(acts, /id="btnNativeGenTemplates"/);
  assert.match(acts, /id="btnNativeSeqContinue"/);
  assert.match(acts, /id="btnNativeSeqStop"/);
  assert.match(acts, /id="nativeSequencesList"/);
  assert.match(acts, /id="nativeActionsList"/);
  assert.match(acts, /id="pushNativeActionBtn"/);
  assert.match(acts, /id="pushNativeSeqBtn"/);
});

test("Map Asset Manager, .pcd/grid importer, per-robot scene binding & Step 2 deploy are wired", async () => {
  const apiJs = await readFile(new URL("../frontend/js/api.js", import.meta.url), "utf8");
  const nav = await readFile(new URL("../frontend/js/tabs/navigation.js", import.meta.url), "utf8");

  assert.match(apiJs, /importNavMap\(/);
  assert.match(apiJs, /setRobotActiveMap\(/);
  assert.match(apiJs, /saveLiveNavMap\(/);
  assert.match(apiJs, /deployNavMapToRobot\(/);
  assert.match(apiJs, /exportNavMapBundleUrl\(/);

  assert.match(nav, /id="navOpenMapManagerBtn"/);
  assert.match(nav, /id="navSaveLiveMapBtn"/);
  assert.match(nav, /id="navDeployMapBtn"/);
  assert.match(nav, /id="navMapManagerDialog"/);
  assert.match(nav, /id="mapImportFileInput"/);
  assert.match(nav, /id="btnImportMapSubmit"/);
  assert.match(nav, /id="mapRegistryList"/);
  assert.match(nav, /id="deployConfirmStationaryChk"/);
  assert.match(nav, /id="btnExecuteDeployMap"/);
  assert.match(nav, /api\.setRobotActiveMap\(/);
});
