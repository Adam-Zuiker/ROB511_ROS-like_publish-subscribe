// Project 1: A* visualizer. Edits an occupancy grid, publishes it on /map,
// calls /plan_path on your live runtime and draws what comes back, with checks
// computed here in the browser (independently of your runtime) so a wrong
// answer is flagged instead of silently drawn.
"use strict";

const COLORS = {
  wall: "#202733", unknownA: "#c3c9d2", unknownB: "#9aa3b0", grid: "#e3e7ee", border: "#9aa3b0",
  path: "#d99a1b", pathCell: "rgba(217, 154, 27, 0.28)", start: "#2f8f52", goal: "#c14a51",
  bad: "#b42318", axis: "#62708a",
};
const W = 800, H = 560, MARGIN = 34;

const $ = (id) => document.getElementById(id);
const bridge = new Bridge();
watchConnection(bridge);

const canvas = $("view");
const ctx = canvas.getContext("2d");
const dpr = window.devicePixelRatio || 1;
canvas.width = W * dpr;
canvas.height = H * dpr;
ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

let grid = null;             // {header, info, data}, exactly what gets published on /map
let mapSource = "";
let mapDirty = true;         // edited since the last publish
let lastPublished = "";      // JSON of the last map this page published
let start = null;            // {cell: [x, y], frac: [fx, fy]}: world point = origin + (cell + frac) * res
let goal = null;
let plan = null;             // {poses: [{x, y, z, orientation}]} from the last successful reply
let pathSeq = 0;
let lastPath = null;
let planning = false;
let planAgain = false;

// -- geometry: the spec's formulas, written again here on purpose ---------------

const fmt = (n) => String(+Number(n).toFixed(4));

function worldToCell(x, y) {
  const info = grid.info, o = info.origin.position;
  return [Math.floor((x - o.x) / info.resolution), Math.floor((y - o.y) / info.resolution)];
}

function cellCenter([cx, cy]) {
  const info = grid.info, o = info.origin.position;
  return { x: o.x + (cx + 0.5) * info.resolution, y: o.y + (cy + 0.5) * info.resolution };
}

function endpointWorld(end) {
  const info = grid.info, o = info.origin.position;
  return { x: o.x + (end.cell[0] + end.frac[0]) * info.resolution,
           y: o.y + (end.cell[1] + end.frac[1]) * info.resolution };
}

function inBounds([x, y]) {
  return x >= 0 && y >= 0 && x < grid.info.width && y < grid.info.height;
}

function occupancy([x, y]) {
  return grid.data[y * grid.info.width + x];
}

function isFree(cell) {
  if (!inBounds(cell)) return false;
  const v = occupancy(cell);
  return v >= 0 && v < 50;
}

function bfsMoves(from, to) {
  if (!isFree(from) || !isFree(to)) return null;
  const key = ([x, y]) => `${x},${y}`;
  const dist = new Map([[key(from), 0]]);
  const queue = [from];
  for (let head = 0; head < queue.length; head++) {
    const cell = queue[head];
    if (cell[0] === to[0] && cell[1] === to[1]) return dist.get(key(cell));
    const [x, y] = cell;
    for (const next of [[x, y - 1], [x, y + 1], [x - 1, y], [x + 1, y]]) {
      if (!dist.has(key(next)) && isFree(next)) {
        dist.set(key(next), dist.get(key(cell)) + 1);
        queue.push(next);
      }
    }
  }
  return null;
}

// -- canvas layout: y points up, like the map frame ------------------------------

function layout() {
  const { width, height } = grid.info;
  const s = Math.max(1, Math.min((W - 2 * MARGIN) / width, (H - 2 * MARGIN) / height));
  return { s, left: (W - s * width) / 2, top: (H - s * height) / 2 };
}

function worldToCanvas(x, y, L) {
  const info = grid.info, o = info.origin.position;
  const u = (x - o.x) / info.resolution, v = (y - o.y) / info.resolution;
  return [L.left + u * L.s, L.top + (info.height - v) * L.s];
}

function eventHit(event) {
  if (!grid) return null;
  const rect = canvas.getBoundingClientRect();
  const px = (event.clientX - rect.left) * W / rect.width;
  const py = (event.clientY - rect.top) * H / rect.height;
  const L = layout();
  const u = (px - L.left) / L.s, v = grid.info.height - (py - L.top) / L.s;
  const cell = [Math.floor(u), Math.floor(v)];
  const info = grid.info, o = info.origin.position;
  return { cell, frac: [u - cell[0], v - cell[1]],
           world: { x: o.x + u * info.resolution, y: o.y + v * info.resolution } };
}

// -- drawing ---------------------------------------------------------------------

function freeShade(v) {
  const t = v / 49;
  const mix = (a, b) => Math.round(a + (b - a) * t);
  return `rgb(${mix(255, 201)}, ${mix(255, 209)}, ${mix(255, 220)})`;
}

function draw() {
  ctx.clearRect(0, 0, W, H);
  if (!grid) {
    ctx.fillStyle = COLORS.axis;
    ctx.font = "16px system-ui, sans-serif";
    ctx.fillText("No map yet: load maps/student_map.json or press Apply.", 20, 30);
    return;
  }
  const L = layout();
  const { width, height, resolution } = grid.info;
  const o = grid.info.origin.position;

  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const v = occupancy([x, y]);
      const [px, py] = [L.left + x * L.s, L.top + (height - 1 - y) * L.s];
      if (v < 0) {
        ctx.fillStyle = COLORS.unknownA;
        ctx.fillRect(px, py, L.s, L.s);
        if (L.s >= 8) {
          ctx.strokeStyle = COLORS.unknownB;
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(px, py + L.s);
          ctx.lineTo(px + L.s, py);
          ctx.moveTo(px, py + L.s / 2);
          ctx.lineTo(px + L.s / 2, py);
          ctx.moveTo(px + L.s / 2, py + L.s);
          ctx.lineTo(px + L.s, py + L.s / 2);
          ctx.stroke();
        }
      } else {
        ctx.fillStyle = v >= 50 ? COLORS.wall : freeShade(v);
        ctx.fillRect(px, py, L.s, L.s);
      }
    }
  }

  if (plan) {
    ctx.fillStyle = COLORS.pathCell;
    for (const pose of plan.poses) {
      const cell = worldToCell(pose.x, pose.y);
      if (inBounds(cell)) ctx.fillRect(L.left + cell[0] * L.s, L.top + (height - 1 - cell[1]) * L.s, L.s, L.s);
    }
  }

  if (L.s >= 6) {
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 1; x < width; x++) {
      ctx.moveTo(L.left + x * L.s + 0.5, L.top);
      ctx.lineTo(L.left + x * L.s + 0.5, L.top + height * L.s);
    }
    for (let y = 1; y < height; y++) {
      ctx.moveTo(L.left, L.top + y * L.s + 0.5);
      ctx.lineTo(L.left + width * L.s, L.top + y * L.s + 0.5);
    }
    ctx.stroke();
  }
  ctx.strokeStyle = COLORS.border;
  ctx.strokeRect(L.left, L.top, width * L.s, height * L.s);

  ctx.fillStyle = COLORS.axis;
  ctx.font = "12px system-ui, sans-serif";
  ctx.textAlign = "left";
  ctx.fillText(`(${fmt(o.x)}, ${fmt(o.y)})`, L.left, L.top + height * L.s + 16);
  ctx.textAlign = "right";
  ctx.fillText(`(${fmt(o.x + width * resolution)}, ${fmt(o.y + height * resolution)})`, L.left + width * L.s, L.top - 6);
  ctx.textAlign = "center";
  ctx.fillText("x →", L.left + width * L.s / 2, L.top + height * L.s + 16);
  ctx.save();
  ctx.translate(L.left - 10, L.top + height * L.s / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText("y →", 0, 0);
  ctx.restore();

  if (plan && plan.poses.length) {
    const points = plan.poses.map((pose) => worldToCanvas(pose.x, pose.y, L));
    ctx.strokeStyle = COLORS.path;
    ctx.lineWidth = Math.max(2, L.s * 0.15);
    ctx.lineJoin = "round";
    ctx.beginPath();
    points.forEach(([px, py], i) => (i ? ctx.lineTo(px, py) : ctx.moveTo(px, py)));
    ctx.stroke();
    const r = Math.max(2, L.s * 0.12);
    plan.poses.forEach((pose, i) => {
      const [px, py] = points[i];
      if (isCellCenter(pose)) {
        ctx.fillStyle = COLORS.path;
        ctx.beginPath();
        ctx.arc(px, py, r, 0, 2 * Math.PI);
        ctx.fill();
      } else {
        const d = Math.max(4, L.s * 0.25);
        ctx.strokeStyle = COLORS.bad;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(px - d, py - d);
        ctx.lineTo(px + d, py + d);
        ctx.moveTo(px + d, py - d);
        ctx.lineTo(px - d, py + d);
        ctx.stroke();
      }
    });
  }

  drawEndpoint(start, COLORS.start, "S", L);
  drawEndpoint(goal, COLORS.goal, "G", L);
}

function drawEndpoint(end, color, letter, L) {
  if (!end) return;
  const w = endpointWorld(end);
  const [px, py] = worldToCanvas(w.x, w.y, L);
  const r = Math.max(5, L.s * 0.32);
  ctx.fillStyle = color;
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(px, py, r, 0, 2 * Math.PI);
  ctx.fill();
  ctx.stroke();
  if (r >= 8) {
    ctx.fillStyle = "#ffffff";
    ctx.font = `600 ${Math.round(r * 1.1)}px system-ui, sans-serif`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(letter, px, py + 1);
    ctx.textBaseline = "alphabetic";
  }
}

// -- the map ---------------------------------------------------------------------

function mapProblem(msg) {
  if (!msg || typeof msg !== "object") return "not an object";
  const info = msg.info;
  if (!info || typeof info !== "object") return "no info";
  const { width, height, resolution } = info;
  if (!Number.isInteger(width) || width < 1 || !Number.isInteger(height) || height < 1) return "bad width/height";
  if (typeof resolution !== "number" || !(resolution > 0)) return "bad resolution";
  const p = info.origin && info.origin.position;
  if (!p || typeof p.x !== "number" || typeof p.y !== "number") return "bad origin.position";
  if (!Array.isArray(msg.data) || msg.data.length !== width * height) return "data length is not width * height";
  return "";
}

function makeInfo(width, height, resolution, ox, oy) {
  return { resolution, width, height,
           origin: { position: { x: ox, y: oy, z: 0.0 }, orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 } } };
}

function adoptMap(msg, source) {
  const problem = mapProblem(msg);
  if (problem) {
    $("map-info").textContent = `Ignored a map from ${source}: ${problem}.`;
    return false;
  }
  grid = { header: msg.header || { frame_id: "map" }, info: JSON.parse(JSON.stringify(msg.info)), data: msg.data.slice() };
  mapSource = source;
  $("map-width").value = grid.info.width;
  $("map-height").value = grid.info.height;
  $("map-res").value = grid.info.resolution;
  $("map-ox").value = grid.info.origin.position.x;
  $("map-oy").value = grid.info.origin.position.y;
  placeEndpoints();
  plan = null;
  return true;
}

function placeEndpoints() {
  const free = [];
  for (let y = 0; y < grid.info.height; y++)
    for (let x = 0; x < grid.info.width; x++)
      if (isFree([x, y])) free.push([x, y]);
  if (!start || !inBounds(start.cell)) start = free.length ? { cell: free[0], frac: [0.5, 0.5] } : null;
  if (!goal || !inBounds(goal.cell)) goal = free.length ? { cell: free[free.length - 1], frac: [0.5, 0.5] } : null;
}

function updateMapInfo() {
  if (!grid) return;
  const { width, height, resolution } = grid.info, o = grid.info.origin.position;
  $("map-info").textContent = `${width} × ${height} cells, ${fmt(resolution)} m/cell, origin (${fmt(o.x)}, ${fmt(o.y)}). ` +
    `From ${mapSource}; ${mapDirty ? "not published since the last edit" : "published to the runtime"}.`;
}

async function publishMap() {
  lastPublished = JSON.stringify(grid);
  await bridge.publish("/map", "nav_msgs/OccupancyGrid", grid, 2);
  mapDirty = false;
  updateMapInfo();
}

async function loadStudentMap() {
  try {
    const response = await fetch("/api/student_map");
    const msg = await response.json();
    if (!response.ok) throw new Error(msg.error || `HTTP ${response.status}`);
    if (adoptMap(msg, "maps/student_map.json")) {
      mapDirty = true;
      afterEdit();
    }
    return true;
  } catch (error) {
    $("map-info").textContent = `Could not load maps/student_map.json: ${error.message}`;
    return false;
  }
}

function applyMap() {
  const width = Number($("map-width").value), height = Number($("map-height").value);
  const resolution = Number($("map-res").value);
  const ox = Number($("map-ox").value), oy = Number($("map-oy").value);
  if (!Number.isInteger(width) || !Number.isInteger(height) || width < 1 || height < 1 || width * height > 250000) {
    $("map-info").textContent = "Width and height must be positive integers (at most 250000 cells).";
    return;
  }
  if (!(resolution > 0) || !Number.isFinite(resolution) || !Number.isFinite(ox) || !Number.isFinite(oy)) {
    $("map-info").textContent = "Resolution must be positive; origin must be a number.";
    return;
  }
  const data = new Array(width * height).fill(0);
  if (grid) {
    for (let y = 0; y < Math.min(height, grid.info.height); y++)
      for (let x = 0; x < Math.min(width, grid.info.width); x++)
        data[y * width + x] = occupancy([x, y]);
  }
  grid = { header: { frame_id: "map" }, info: makeInfo(width, height, resolution, ox, oy), data };
  mapSource = mapSource || "this page";
  mapDirty = true;
  placeEndpoints();
  afterEdit();
}

// -- planning and checking -------------------------------------------------------

function poseStamped(w) {
  return { header: { frame_id: "map" },
           pose: { position: { x: w.x, y: w.y, z: 0.0 }, orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 } } };
}

function extractPoses(reply) {
  const list = reply && reply.values && reply.values.plan && reply.values.plan.poses;
  if (!Array.isArray(list)) return null;
  const poses = [];
  for (const stamped of list) {
    const p = stamped && stamped.pose && stamped.pose.position;
    if (!p || typeof p.x !== "number" || typeof p.y !== "number") return null;
    poses.push({ x: p.x, y: p.y, z: p.z, orientation: stamped.pose.orientation });
  }
  return poses;
}

function isCellCenter(pose) {
  const c = cellCenter(worldToCell(pose.x, pose.y));
  const tol = 1e-6 * grid.info.resolution;
  return Math.abs(pose.x - c.x) <= tol && Math.abs(pose.y - c.y) <= tol;
}

function isIdentity(q) {
  return !!q && q.x === 0 && q.y === 0 && q.z === 0 && q.w === 1;
}

const same = (a, b) => a[0] === b[0] && a[1] === b[1];
const cellText = (c) => `(${c[0]}, ${c[1]})`;

function evaluate(reply, poses, published, s, g) {
  const checks = [];
  const sCell = worldToCell(s.x, s.y), gCell = worldToCell(g.x, g.y);
  const best = bfsMoves(sCell, gCell);
  const why = !isFree(sCell) ? `start cell ${cellText(sCell)} is outside the map or blocked`
            : !isFree(gCell) ? `goal cell ${cellText(gCell)} is outside the map or blocked`
            : best === null ? "BFS finds no route" : `BFS finds a ${best}-move route`;

  if (reply.result !== true) {
    const status = reply.status ? ` ("${reply.status}")` : "";
    checks.push(best === null ? ["pass", `runtime failed${status}, as expected: ${why}`]
                              : ["fail", `runtime failed${status}, but ${why}`]);
    checks.push(published ? ["fail", "/path was published for a failed plan"]
                          : ["pass", "/path was not published for the failure"]);
    return checks;
  }

  checks.push(best === null ? ["fail", `runtime returned a plan, but ${why}`] : ["pass", `runtime succeeded; ${why}`]);
  if (!poses) return [...checks, ["fail", "reply has no values.plan.poses list of positions"]];
  if (!poses.length) return [...checks, ["fail", "plan has no poses"]];
  const frame = reply.values.plan.header && reply.values.plan.header.frame_id;
  checks.push(frame === "map" ? ["pass", "plan header.frame_id is \"map\""] : ["fail", `plan header.frame_id is ${JSON.stringify(frame)}`]);

  const cells = poses.map((p) => worldToCell(p.x, p.y));
  checks.push(same(cells[0], sCell) ? ["pass", `starts at the start cell ${cellText(sCell)}`]
                                    : ["fail", `starts at ${cellText(cells[0])}, start cell is ${cellText(sCell)}`]);
  const last = cells[cells.length - 1];
  checks.push(same(last, gCell) ? ["pass", `ends at the goal cell ${cellText(gCell)}`]
                                : ["fail", `ends at ${cellText(last)}, goal cell is ${cellText(gCell)}`]);

  const blocked = cells.findIndex((c) => !isFree(c));
  checks.push(blocked < 0 ? ["pass", "every pose is in a free, in-bounds cell"]
                          : ["fail", `pose ${blocked} is in ${cellText(cells[blocked])}, which is outside or blocked`]);

  const badStep = cells.findIndex((c, i) => i > 0 && Math.abs(c[0] - cells[i - 1][0]) + Math.abs(c[1] - cells[i - 1][1]) !== 1);
  checks.push(badStep < 0 ? ["pass", "every step is one 4-connected move"]
                          : ["fail", `step ${badStep - 1}: ${cellText(cells[badStep - 1])} → ${cellText(cells[badStep])} is not one 4-connected move`]);

  const offCenter = poses.findIndex((p) => !isCellCenter(p));
  checks.push(offCenter < 0 ? ["pass", "every pose is at a cell center"]
                            : ["fail", `pose ${offCenter} at (${fmt(poses[offCenter].x)}, ${fmt(poses[offCenter].y)}) is not at a cell center`]);
  const badPose = poses.findIndex((p) => p.z !== 0 || !isIdentity(p.orientation));
  checks.push(badPose < 0 ? ["pass", "every pose has z = 0 and identity orientation"]
                          : ["fail", `pose ${badPose} has z = ${poses[badPose].z} or a non-identity orientation`]);

  if (best !== null) {
    const moves = poses.length - 1;
    checks.push(moves === best ? ["pass", `${moves} moves, the minimum`]
                               : ["fail", `${moves} moves, but the minimum is ${best}`]);
  }

  if (!published) checks.push(["fail", "no /path message arrived after the successful plan"]);
  else if (JSON.stringify(published) !== JSON.stringify(reply.values.plan)) checks.push(["fail", "/path differs from the returned plan"]);
  else checks.push(["pass", "/path carried the same plan"]);
  return checks;
}

function showChecks(checks) {
  const list = $("checks");
  list.replaceChildren(...checks.map(([kind, text]) => {
    const item = document.createElement("li");
    item.className = kind;
    item.textContent = text;
    return item;
  }));
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function waitForPath(seqBefore, ms) {
  const deadline = Date.now() + ms;
  while (pathSeq === seqBefore && Date.now() < deadline) await sleep(40);
  return pathSeq !== seqBefore ? lastPath : null;
}

async function ensurePathSubscription() {
  for (let i = 0; i < 25; i++) {
    try {
      if ((await bridge.status()).subscriptions.includes("/path")) return;
    } catch (error) { /* server.py not reachable yet */ }
    await sleep(80);
  }
}

async function planOnce() {
  showChecks([["info", "planning..."]]);
  try {
    await ensurePathSubscription();
    if (mapDirty) await publishMap();
    const s = endpointWorld(start), g = endpointWorld(goal);
    const seqBefore = pathSeq;
    const reply = await bridge.call("/plan_path", { start: poseStamped(s), goal: poseStamped(g), tolerance: 0.0 });
    const text = JSON.stringify(reply, null, 2);
    $("reply").textContent = text.length > 6000 ? text.slice(0, 6000) + "\n... (cut at 6000 characters)" : text;
    const published = await waitForPath(seqBefore, reply.result === true ? 1500 : 600);
    const poses = reply.result === true ? extractPoses(reply) : null;
    plan = poses && poses.length ? { poses } : null;
    showChecks(evaluate(reply, poses, published, s, g));
  } catch (error) {
    plan = null;
    showChecks([["fail", `could not plan: ${error.message}`]]);
  }
  draw();
}

async function runPlan() {
  if (!grid) return;
  if (!start || !goal) {
    showChecks([["info", "choose the start or goal tool and click the grid to place it"]]);
    return;
  }
  if (planning) {
    planAgain = true;
    return;
  }
  planning = true;
  try {
    do {
      planAgain = false;
      await planOnce();
    } while (planAgain);
  } finally {
    planning = false;
  }
}

function afterEdit() {
  plan = null;
  updateMapInfo();
  draw();
  if ($("auto-plan").checked) runPlan();
}

// -- mouse -----------------------------------------------------------------------

const selectedTool = () => document.querySelector('input[name="tool"]:checked').value;
let painting = false;
let edited = false;

function applyTool(event) {
  const hit = eventHit(event);
  if (!hit) return;
  const tool = selectedTool();
  if (tool === "start" || tool === "goal") {
    const end = { cell: hit.cell, frac: $("snap").checked ? [0.5, 0.5] : hit.frac };
    if (tool === "start") start = end; else goal = end;
    edited = true;
  } else if (inBounds(hit.cell)) {
    const index = hit.cell[1] * grid.info.width + hit.cell[0];
    if (grid.data[index] !== Number(tool)) {
      grid.data[index] = Number(tool);
      mapDirty = true;
      edited = true;
    }
  }
  draw();
}

function showReadout(event) {
  const hit = eventHit(event);
  if (!hit) return;
  const state = !inBounds(hit.cell) ? "outside the map"
              : `occupancy ${occupancy(hit.cell)} (${isFree(hit.cell) ? "free" : occupancy(hit.cell) < 0 ? "unknown, blocked" : "blocked"})`;
  $("readout").textContent = `world (${fmt(hit.world.x)}, ${fmt(hit.world.y)}) → cell ${cellText(hit.cell)}: ${state}`;
}

canvas.addEventListener("pointerdown", (event) => {
  if (!grid) return;
  canvas.setPointerCapture(event.pointerId);
  painting = true;
  edited = false;
  applyTool(event);
});
canvas.addEventListener("pointermove", (event) => {
  showReadout(event);
  if (painting && !["start", "goal"].includes(selectedTool())) applyTool(event);
});
canvas.addEventListener("pointerup", () => {
  if (!painting) return;
  painting = false;
  if (edited) afterEdit();
});

// -- controls ----------------------------------------------------------------------

$("load-student").onclick = loadStudentMap;
$("apply-map").onclick = applyMap;
$("clear-map").onclick = () => {
  if (!grid) return;
  grid.data.fill(0);
  mapDirty = true;
  afterEdit();
};
$("plan").onclick = runPlan;
$("publish").onclick = async () => {
  if (!grid) return;
  try {
    await publishMap();
  } catch (error) {
    $("map-info").textContent = `Could not publish: ${error.message}`;
  }
};
$("clear-path").onclick = () => {
  plan = null;
  showChecks([["info", "path cleared"]]);
  draw();
};

bridge.subscribe("/path", "nav_msgs/Path", (msg) => {
  lastPath = msg;
  pathSeq += 1;
});

bridge.subscribe("/map", "nav_msgs/OccupancyGrid", (msg) => {
  if (!$("follow-map").checked || JSON.stringify(msg) === lastPublished) return;
  if (adoptMap(msg, "a /map publication")) {
    mapDirty = false;
    lastPublished = JSON.stringify(grid);
    afterEdit();
  }
});

// -- heap services ---------------------------------------------------------------

function parseNumbers() {
  const parts = $("heap-numbers").value.split(/[\s,]+/).filter(Boolean);
  const numbers = parts.map(Number);
  if (numbers.some((n) => !Number.isFinite(n))) throw new Error("enter numbers separated by commas or spaces");
  return numbers;
}

const sortedCopy = (list) => [...list].sort((a, b) => a - b);
const sameList = (a, b) => Array.isArray(a) && a.length === b.length && a.every((v, i) => v === b[i]);
const isMinHeap = (h) => h.every((v, i) => i === 0 || h[(i - 1) >> 1] <= v);

async function heapCall(service, key, args, verdict) {
  const out = $("heap-reply");
  out.textContent = "calling...";
  try {
    const reply = await bridge.call(service, args);
    const got = reply.values && reply.values[key];
    out.textContent = `${reply.result === true ? verdict(got) : "✗ result is not true"}\n\n${JSON.stringify(reply, null, 2)}`;
  } catch (error) {
    out.textContent = String(error);
  }
}

$("heap-sort").onclick = () => {
  let numbers;
  try { numbers = parseNumbers(); } catch (error) { $("heap-reply").textContent = error.message; return; }
  const expected = sortedCopy(numbers);
  heapCall("/heap_sort", "sorted", { numbers }, (got) =>
    sameList(got, expected) ? "✓ correctly sorted" : `✗ expected ${JSON.stringify(expected)}`);
};

$("heapify").onclick = () => {
  let values;
  try { values = parseNumbers(); } catch (error) { $("heap-reply").textContent = error.message; return; }
  const expected = sortedCopy(values);
  heapCall("/heapify", "heap", { values }, (got) => {
    if (!Array.isArray(got)) return "✗ reply has no heap list";
    if (!sameList(sortedCopy(got), expected)) return `✗ heap holds different values than ${JSON.stringify(values)}`;
    return isMinHeap(got) ? "✓ a valid min-heap of the same values" : "✗ not a min-heap: some parent is larger than its child";
  });
};

// -- start -----------------------------------------------------------------------

draw();
loadStudentMap().then((loaded) => {
  if (!loaded && !grid) applyMap();
});
