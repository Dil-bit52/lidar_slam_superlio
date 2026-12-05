// Replays an LSWC2 clip through the WebAssembly module in Node.js, in the same order as the
// page's worker, and writes a TUM trajectory. With --reference it compares every pose against a
// trajectory written by the native build (web/README.md) and exits 1 on any difference.
//
// With --backend, every odometry output also goes to the backend module (web/slam_backend_web.cpp)
// as the worker hands it over, and the optimized submap trajectory is written to
// --backend-out; --backend-reference compares it with the native build's (web/slam_pipeline_main.cpp)
// within --backend-tolerance metres / quaternion units (default 1e-6) and checks the loop edges.
//
//   node web/replay_node.js MODULE.js CLIP.lswc2.gz PARAMS.json OUT.tum [--reference REF.tum]
//     [--backend BACKEND.js --backend-params BACKEND_PARAMS.json --backend-out SUBMAPS.tum
//      [--backend-reference REF_SUBMAPS.tum] [--backend-tolerance T] [--expect-loops N]]
//
// --expect-loops exits 1 unless the backend accepted at least N loop edges and optimized the graph
// (the loop clip's check: its odometry is not bit-identical to the native build's, so the loop
// closure itself is checked rather than every pose).
'use strict';
const fs = require('fs');
const path = require('path');
const zlib = require('zlib');

const args = process.argv.slice(2);
const option = (name) => {
  const index = args.indexOf(name);
  return index >= 0 ? args.splice(index, 2)[1] : null;
};
const reference = option('--reference');
const backendPath = option('--backend');
const backendParamsPath = option('--backend-params');
const backendOut = option('--backend-out');
const backendReference = option('--backend-reference');
const backendTolerance = Number(option('--backend-tolerance') || '1e-6');
const expectLoops = Number(option('--expect-loops') || '0');
if (backendPath && !(backendParamsPath && backendOut)) {
  console.error('--backend needs --backend-params and --backend-out');
  process.exit(2);
}
const [modulePath, clipPath, paramsPath, outPath] = args;
if (!outPath) {
  console.error('usage: node replay_node.js MODULE.js CLIP.lswc2.gz PARAMS.json OUT.tum [--reference REF.tum]');
  process.exit(2);
}

function zigzagDeltaDecode(src, n, out, stride, offset) {
  let value = 0;
  for (let i = 0; i < n; i++) {
    const z = src[i];
    value += (z >>> 1) ^ -(z & 1);
    out[i * stride + offset] = value;
  }
}

const loadBackend = backendPath ? require(path.resolve(backendPath))() : Promise.resolve(null);
Promise.all([require(path.resolve(modulePath))(), loadBackend]).then(([M, B]) => {
  let bytes = fs.readFileSync(clipPath);
  if (clipPath.endsWith('.gz')) bytes = zlib.gunzipSync(bytes);
  const buffer = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
  const dv = new DataView(buffer);
  if (Buffer.from(buffer, 0, 5).toString() !== 'LSWC2') throw new Error('not an LSWC2 clip');
  const jsonLen = dv.getUint32(8, true);
  const header = JSON.parse(Buffer.from(buffer, 12, jsonLen).toString());
  let off = 12 + jsonLen;
  if (!M.ccall('slam_create', 'number', ['string'], [fs.readFileSync(paramsPath, 'utf8')])) process.exit(1);
  if (B && !B.ccall('backend_create', 'number', ['string'], [fs.readFileSync(backendParamsPath, 'utf8')])) {
    process.exit(1);
  }

  // Takes the odometry outputs so far, as the worker does after each scan: the pose (and, with the
  // backend, the pose and deskewed scan go to the backend).
  const poses = [];
  let posePtr = 0;
  let pointsPtr = 0;
  let pointsCap = 0;
  if (B) posePtr = B._malloc(7 * 8);
  const drain = () => {
    for (let i = 0; i < M._slam_output_count(); i++) {
      const p = M._slam_output_pose(i) / 8;
      const pose = Array.from(M.HEAPF64.subarray(p, p + 8));
      poses.push(pose);
      if (!B) continue;
      const n = M._slam_output_point_count(i);
      const src = M._slam_output_points(i) / 4;
      if (n * 3 > pointsCap) {
        if (pointsCap) B._free(pointsPtr);
        pointsCap = n * 3;
        pointsPtr = B._malloc(pointsCap * 4);
      }
      B.HEAPF32.set(M.HEAPF32.subarray(src, src + n * 3), pointsPtr / 4);
      B.HEAPF64.set(pose.slice(1), posePtr / 8);
      if (B._backend_add_frame(pose[0], posePtr, n, pointsPtr) < 0) process.exit(1);
    }
    M._slam_clear_outputs();
  };

  const imus = [];
  for (let i = 0; i < header.n_imu; i++, off += 56) {
    imus.push({ sec: dv.getInt32(off, true), nsec: dv.getUint32(off + 4, true), off: off + 8 });
  }
  const imuPtr = M._malloc(48);
  const feedImu = (m) => {
    M.HEAPU8.set(new Uint8Array(buffer, m.off, 48), imuPtr);
    M._slam_add_imu(m.sec, m.nsec, imuPtr);
  };
  const before = (a, sec, nsec) => a.sec < sec || (a.sec === sec && a.nsec <= nsec);
  let next = 0;
  let cap = 0;
  let xyzPtr = 0;
  let dtPtr = 0;
  let xyz = new Int16Array(0);
  let dt = new Uint16Array(0);
  for (let k = 0; k < header.n_scans; k++) {
    const sec = dv.getInt32(off, true);
    const nsec = dv.getUint32(off + 4, true);
    const n = dv.getUint32(off + 8, true);
    off += 12;
    if (n > cap) {
      if (cap) { M._free(xyzPtr); M._free(dtPtr); }
      cap = n;
      xyzPtr = M._malloc(n * 6);
      dtPtr = M._malloc(n * 2);
      xyz = new Int16Array(n * 3);
      dt = new Uint16Array(n);
    }
    for (let c = 0; c < 3; c++, off += n * 2) zigzagDeltaDecode(new Uint16Array(buffer.slice(off, off + n * 2)), n, xyz, 3, c);
    zigzagDeltaDecode(new Uint16Array(buffer.slice(off, off + n * 2)), n, dt, 1, 0);
    off += n * 2;
    M.HEAPU8.set(new Uint8Array(xyz.buffer, 0, n * 6), xyzPtr);
    M.HEAPU8.set(new Uint8Array(dt.buffer, 0, n * 2), dtPtr);
    while (next < imus.length && before(imus[next], sec, nsec)) feedImu(imus[next++]);
    M._slam_add_scan(sec, nsec, n, xyzPtr, dtPtr);
    drain();
  }
  while (next < imus.length) feedImu(imus[next++]);
  drain();
  fs.writeFileSync(outPath, poses.map((v) => v.map((x) => x.toFixed(9)).join(' ')).join('\n') + '\n');
  console.error(`poses ${poses.length}`);
  if (reference) {
    const ref = fs.readFileSync(reference, 'utf8').trim().split('\n').map((l) => l.split(' ').map(Number));
    let worst = 0;
    if (ref.length !== poses.length) {
      console.error(`reference has ${ref.length} poses, this run ${poses.length}`);
      process.exit(1);
    }
    ref.forEach((r, i) => r.forEach((x, j) => { worst = Math.max(worst, Math.abs(x - poses[i][j])); }));
    console.error(`largest difference from the reference: ${worst}`);
    if (worst > 1e-9) process.exit(1);
  }
  if (B) {
    const tum = B.UTF8ToString(B._backend_trajectory_tum());
    fs.writeFileSync(backendOut, tum);
    const loops = [];
    for (let i = 0; i < B._backend_loop_count(); i++) {
      const p = B._backend_loop_pair(i) / 4;
      loops.push(`${B.HEAP32[p]} -> ${B.HEAP32[p + 1]}`);
    }
    console.error(`submaps ${B._backend_submap_count()}, loop edges ${loops.length}` +
      ` (${loops.join(', ')}), optimizations ${B._backend_optimization_count()}`);
    if (loops.length < expectLoops || (expectLoops > 0 && B._backend_optimization_count() === 0)) {
      console.error(`expected at least ${expectLoops} loop edges and an optimization`);
      process.exit(1);
    }
    if (backendReference) {
      const parse = (text) => text.trim().split('\n').filter(Boolean).map((l) => l.split(' ').map(Number));
      const ref = parse(fs.readFileSync(backendReference, 'utf8'));
      const run = parse(tum);
      if (ref.length !== run.length) {
        console.error(`backend reference has ${ref.length} submaps, this run ${run.length}`);
        process.exit(1);
      }
      let worst = 0;
      ref.forEach((r, i) => r.forEach((x, j) => { worst = Math.max(worst, Math.abs(x - run[i][j])); }));
      console.error(`largest submap pose difference from the backend reference: ${worst}`);
      if (worst > backendTolerance) process.exit(1);
    }
  }
});
