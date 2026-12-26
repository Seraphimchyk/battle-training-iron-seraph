// Iron Seraph — Original Season 3 ("Combined Arms", s3.0.1) Armor Controller
// Architecture:
//   - Precomputed 4-connected weighted Dijkstra flow fields per objective (strict terrainSpeed > 0, no corner clipping)
//   - Tile-exact LOS / elevation / building / ruin / forest / friendly-fire raycaster
//   - Halt-to-fire dispersion control, ballistic target leading, front-armor angling, anti-air discipline
//   - Phase-aware macro (early flank scoring -> tick-500 heavy centre push -> flank conversion)
//   - Safe drone reconnaissance orbiting outside enemy anti-air envelopes + incoming artillery dodge

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;
const ANG_TO_RAD = TWO_PI / FULL;
const RAD_TO_ANG = FULL / TWO_PI;

let rules, map, side, W, H;
let objectives = [];
let passableGrid;   // Uint8Array(W*H): 1 if terrainSpeed > 0
let tileCost;       // Uint16Array(W*H): scaled traversal cost
let flowDist = [];  // Int32Array per objective + enemy spawn
let centreIdx = 0;
let myFlankIdx = -1;
let enemyFlankIdx = -1;
let mySpawn = [0, 0];
let enemySpawn = [0, 0];

// Persistent per-match state
let contactMem = new Map();
let unitMem = new Map(); // id -> { stuckTicks, evadeTicks, evadeDir, lastX, lastY }
let lastSayTick = -100;

function hypot2(dx, dy) { return Math.hypot(dx, dy); }
function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) {
  return Math.round(Math.atan2(by - ay, bx - ax) * RAD_TO_ANG) & (FULL - 1);
}
function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > 2048 ? d - FULL : d;
}
function clampInt(v, lo, hi) {
  const r = Math.round(v);
  return r < lo ? lo : (r > hi ? hi : r);
}
function tileIndex(tx, ty) { return ty * W + tx; }
function isPassTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passableGrid[ty * W + tx] === 1;
}
function getGround(idx) {
  return map.ground ? map.ground[idx] : map.heights[idx];
}

// Fast binary min-heap Dijkstra (4-connected) for weighted terrain travel times
function computeFlowField(goalTx, goalTy) {
  const N = W * H;
  const distArr = new Int32Array(N);
  distArr.fill(0x3fffffff);

  // Snap goal to nearest passable tile if needed
  let gx = Math.max(0, Math.min(W - 1, goalTx));
  let gy = Math.max(0, Math.min(H - 1, goalTy));
  if (!isPassTile(gx, gy)) {
    let found = false;
    for (let rad = 1; rad <= 12 && !found; rad++) {
      for (let dy = -rad; dy <= rad && !found; dy++) {
        for (let dx = -rad; dx <= rad && !found; dx++) {
          if (Math.abs(dx) !== rad && Math.abs(dy) !== rad) continue;
          if (isPassTile(gx + dx, gy + dy)) {
            gx += dx; gy += dy; found = true;
          }
        }
      }
    }
  }

  // Binary heap arrays (key = dist, val = cell index)
  const hKey = new Int32Array(N * 2);
  const hVal = new Int32Array(N * 2);
  let hSize = 0;

  function push(k, v) {
    let i = hSize++;
    hKey[i] = k; hVal[i] = v;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (hKey[p] <= hKey[i]) break;
      const tk = hKey[p]; hKey[p] = hKey[i]; hKey[i] = tk;
      const tv = hVal[p]; hVal[p] = hVal[i]; hVal[i] = tv;
      i = p;
    }
  }
  function pop() {
    const v = hVal[0], k = hKey[0];
    hSize--;
    if (hSize > 0) {
      hKey[0] = hKey[hSize]; hVal[0] = hVal[hSize];
      let i = 0;
      while (true) {
        const l = (i << 1) + 1;
        const r = l + 1;
        let m = i;
        if (l < hSize && hKey[l] < hKey[m]) m = l;
        if (r < hSize && hKey[r] < hKey[m]) m = r;
        if (m === i) break;
        const tk = hKey[i]; hKey[i] = hKey[m]; hKey[m] = tk;
        const tv = hVal[i]; hVal[i] = hVal[m]; hVal[m] = tv;
        i = m;
      }
    }
    return [k, v];
  }

  const startIdx = gy * W + gx;
  distArr[startIdx] = 0;
  push(0, startIdx);

  const dirs = [-1, 1, -W, W];
  while (hSize > 0) {
    const [d, cur] = pop();
    if (d > distArr[cur]) continue;
    const cx = cur % W;
    const cy = (cur - cx) / W;
    for (let k = 0; k < 4; k++) {
      if (k === 0 && cx === 0) continue;
      if (k === 1 && cx === W - 1) continue;
      if (k === 2 && cy === 0) continue;
      if (k === 3 && cy === H - 1) continue;
      const nxt = cur + dirs[k];
      if (passableGrid[nxt] === 0) continue;
      // Slight penalty near impassable walls so hulls stay centred in lanes/streets
      const nd = d + tileCost[nxt];
      if (nd < distArr[nxt]) {
        distArr[nxt] = nd;
        push(nd, nxt);
      }
    }
  }
  return distArr;
}

// Compute desired heading using precomputed flow field with 2-tile lookahead & corner safety
function flowHeading(field, ux, uy, fallbackX, fallbackY) {
  const tx = Math.max(0, Math.min(W - 1, Math.floor(ux / FP)));
  const ty = Math.max(0, Math.min(H - 1, Math.floor(uy / FP)));
  const curIdx = ty * W + tx;
  const curD = field[curIdx];
  if (curD >= 0x3fffffff) {
    return angleTo(ux, uy, fallbackX, fallbackY);
  }
  if (curD <= 16) {
    return angleTo(ux, uy, fallbackX, fallbackY);
  }

  // Evaluate 8 neighbors (diagonals only if BOTH orthogonal sides are passable -> no corner clip!)
  let bestD = curD;
  let bestX = tx;
  let bestY = ty;
  const cand = [
    [1, 0], [-1, 0], [0, 1], [0, -1],
    [1, 1], [1, -1], [-1, 1], [-1, -1],
  ];
  for (let i = 0; i < cand.length; i++) {
    const dx = cand[i][0], dy = cand[i][1];
    const nx = tx + dx, ny = ty + dy;
    if (!isPassTile(nx, ny)) continue;
    if (dx !== 0 && dy !== 0) {
      if (!isPassTile(tx + dx, ty) || !isPassTile(tx, ty + dy)) continue;
    }
    const nd = field[ny * W + nx];
    if (nd < bestD) {
      bestD = nd; bestX = nx; bestY = ny;
    }
  }

  // 2-step smooth lookahead when straight path is clear
  let lx = bestX, ly = bestY;
  let bestD2 = bestD;
  for (let i = 0; i < 4; i++) {
    const dx = cand[i][0], dy = cand[i][1];
    const nx = bestX + dx, ny = bestY + dy;
    if (!isPassTile(nx, ny)) continue;
    const nd = field[ny * W + nx];
    if (nd < bestD2) {
      // verify corner clearance from (tx, ty) to (nx, ny)
      if (isPassTile(nx, ty) && isPassTile(tx, ny)) {
        bestD2 = nd; lx = nx; ly = ny;
      }
    }
  }
  return angleTo(ux, uy, lx * FP + 32768, ly * FP + 32768);
}

// Tile-exact line-of-fire check (terrain heights, buildings, ruins, forest cap, friendly fire)
function checkDirectShot(u, spec, tx, ty, myUnits) {
  const x0 = u.x / FP, y0 = u.y / FP;
  const x1 = tx / FP, y1 = ty / FP;
  const dx = x1 - x0, dy = y1 - y0;
  const totalDist = Math.hypot(dx, dy);
  if (totalDist < 0.25) return { clear: true, friendlyBlocked: false };

  // 1. Friendly-fire check against alive friendly ground hulls
  if (rules.friendlyFire) {
    const invLen = 1 / totalDist;
    const ux = dx * invLen, uy = dy * invLen;
    for (let i = 0; i < myUnits.length; i++) {
      const f = myUnits[i];
      if (!f.alive || f.id === u.id) continue;
      if (rules.units[f.kind].air) continue;
      const fx = f.x / FP - x0, fy = f.y / FP - y0;
      const proj = fx * ux + fy * uy;
      if (proj <= 0.1 || proj >= totalDist - 0.1) continue;
      const perp = Math.abs(fx * uy - fy * ux);
      const safeR = (rules.units[f.kind].radius / FP) + 0.55;
      if (perp < safeR) {
        return { clear: false, friendlyBlocked: true };
      }
    }
  }

  // 2. Supercover / fine-step terrain & building & forest check
  const startIdx = Math.max(0, Math.min(H - 1, Math.floor(y0))) * W + Math.max(0, Math.min(W - 1, Math.floor(x0)));
  const endIdx = Math.max(0, Math.min(H - 1, Math.floor(y1))) * W + Math.max(0, Math.min(W - 1, Math.floor(x1)));
  const z0 = getGround(startIdx) + spec.eyeHeight;
  const z1 = getGround(endIdx) + 3;

  const steps = Math.max(2, Math.ceil(totalDist * 3));
  let forestCount = 0;
  let prevIdx = startIdx;
  let prevTx = Math.floor(x0), prevTy = Math.floor(y0);
  const forestMax = rules.forestStopsShellsAfter || 4;

  for (let s = 1; s < steps; s++) {
    const t = s / steps;
    const px = x0 + dx * t;
    const py = y0 + dy * t;
    const cx = Math.floor(px);
    const cy = Math.floor(py);
    if (cx < 0 || cy < 0 || cx >= W || cy >= H) return { clear: false, friendlyBlocked: false };
    const idx = cy * W + cx;
    if (idx === prevIdx) continue;
    const z = z0 + (z1 - z0) * t;

    // Corner rule if diagonal tile transition
    if (cx !== prevTx && cy !== prevTy) {
      const iA = prevTy * W + cx;
      const iB = cy * W + prevTx;
      const bA = (map.terrain[iA] === 6) || (map.heights[iA] > z);
      const bB = (map.terrain[iB] === 6) || (map.heights[iB] > z);
      if (bA && bB) return { clear: false, friendlyBlocked: false };
    }

    const terr = map.terrain[idx];
    if (terr === 6) return { clear: false, friendlyBlocked: false }; // ruin blocks shells
    if (map.heights[idx] > z) return { clear: false, friendlyBlocked: false }; // building / ridge
    if (terr === 1) {
      forestCount++;
      if (forestCount >= forestMax) return { clear: false, friendlyBlocked: false };
    }
    prevIdx = idx; prevTx = cx; prevTy = cy;
  }
  return { clear: true, friendlyBlocked: false };
}

function getSafeHeading(ux, uy, wantAng, stepTiles) {
  const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1536, -1536];
  for (let i = 0; i < offsets.length; i++) {
    const a = (wantAng + offsets[i]) & (FULL - 1);
    const rad = a * ANG_TO_RAD;
    const nx1 = Math.floor((ux + Math.cos(rad) * FP * stepTiles) / FP);
    const ny1 = Math.floor((uy + Math.sin(rad) * FP * stepTiles) / FP);
    const nx2 = Math.floor((ux + Math.cos(rad) * FP * (stepTiles * 0.55)) / FP);
    const ny2 = Math.floor((uy + Math.sin(rad) * FP * (stepTiles * 0.55)) / FP);
    if (isPassTile(nx1, ny1) && isPassTile(nx2, ny2)) return a;
  }
  return wantAng;
}

function leadTarget(u, spec, c) {
  const d = dist(u.x, u.y, c.x, c.y);
  const sSpeed = spec.gun.shellSpeed || 131072;
  const flightTicks = Math.min(22, d / sSpeed);
  const rad = c.heading * ANG_TO_RAD;
  const vx = Math.cos(rad) * c.speed;
  const vy = Math.sin(rad) * c.speed;
  const lx = clampInt(c.x + vx * flightTicks * 0.85, FP, (W - 1) * FP);
  const ly = clampInt(c.y + vy * flightTicks * 0.85, FP, (H - 1) * FP);
  return [lx, ly];
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // Season 3 Combined Arms optimal 12-pt versatile squad:
    // 2 MBTs (frontline + centre hold), 1 Drone (aerial vision), 1 Scout (flank cap + anti-air)
    const pick = ["mbt", "mbt", "drone", "scout"];
    const cost = pick.reduce((sum, k) => sum + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.every(k => d.roster.includes(k))) return pick;
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;
    objectives = h.objectives || [];
    contactMem = new Map();
    unitMem = new Map();
    lastSayTick = -100;

    mySpawn = [map.spawns[side][0] * FP + 32768, map.spawns[side][1] * FP + 32768];
    enemySpawn = [map.spawns[1 - side][0] * FP + 32768, map.spawns[1 - side][1] * FP + 32768];

    const N = W * H;
    passableGrid = new Uint8Array(N);
    tileCost = new Uint16Array(N);
    for (let i = 0; i < N; i++) {
      const spd = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (spd > 0) {
        passableGrid[i] = 1;
        // Base cost inversely proportional to speed (road=10, plain=16, ford=27, forest=32)
        tileCost[i] = Math.max(8, Math.round((16 * FP) / spd));
      } else {
        passableGrid[i] = 0;
        tileCost[i] = 65535;
      }
    }
    // Add modest wall-hugging avoidance (+4 cost if orthogonally adjacent to impassable tile)
    for (let y = 1; y < H - 1; y++) {
      const row = y * W;
      for (let x = 1; x < W - 1; x++) {
        const idx = row + x;
        if (!passableGrid[idx]) continue;
        if (!passableGrid[idx - 1] || !passableGrid[idx + 1] || !passableGrid[idx - W] || !passableGrid[idx + W]) {
          tileCost[idx] += 4;
        }
      }
    }

    // Identify centre objective (highest weight / closest to map center) and flank objectives
    const cx = (W / 2) * FP, cy = (H / 2) * FP;
    centreIdx = 0;
    let bestCentreScore = -1e9;
    for (let i = 0; i < objectives.length; i++) {
      const o = objectives[i];
      const sc = o.weight * 100 - dist(o.x, o.y, cx, cy) / FP;
      if (sc > bestCentreScore) { bestCentreScore = sc; centreIdx = i; }
    }
    myFlankIdx = -1;
    enemyFlankIdx = -1;
    let bestMyD = Infinity, bestEnD = Infinity;
    for (let i = 0; i < objectives.length; i++) {
      if (i === centreIdx) continue;
      const o = objectives[i];
      const dm = dist(o.x, o.y, mySpawn[0], mySpawn[1]);
      const de = dist(o.x, o.y, enemySpawn[0], enemySpawn[1]);
      if (dm < bestMyD) { bestMyD = dm; myFlankIdx = i; }
      if (de < bestEnD) { bestEnD = de; enemyFlankIdx = i; }
    }
    if (myFlankIdx === enemyFlankIdx && objectives.length === 2) {
      enemyFlankIdx = centreIdx;
    }

    // Precompute Dijkstra flow fields for all objectives + enemy spawn + own spawn
    flowDist = [];
    for (let i = 0; i < objectives.length; i++) {
      flowDist.push(computeFlowField(Math.floor(objectives[i].x / FP), Math.floor(objectives[i].y / FP)));
    }
    // index objectives.length = enemy spawn, objectives.length + 1 = own spawn
    flowDist.push(computeFlowField(map.spawns[1 - side][0], map.spawns[1 - side][1]));
    flowDist.push(computeFlowField(map.spawns[side][0], map.spawns[side][1]));
  },

  tick(o) {
    const tick = o.tick;
    const objs = o.objectives || objectives;
    const centreOpenTick = (rules.objectives && rules.objectives.centreOpensAt) || 0;

    // 1. Update contact memory
    const visibleById = new Map();
    for (let i = 0; i < o.contacts.length; i++) {
      const c = o.contacts[i];
      visibleById.set(c.id, c);
      contactMem.set(c.id, {
        id: c.id, kind: c.kind, x: c.x, y: c.y,
        heading: c.heading, speed: c.speed, hpFrac: c.hpFrac, lastTick: tick,
      });
    }
    for (const [id, m] of contactMem) {
      if (tick - m.lastTick > 420) contactMem.delete(id);
    }

    // Focus-fire coordination: pick a shared priority ground target among visible enemies
    const mbtUnits = [];
    const aliveUnits = [];
    for (let i = 0; i < o.units.length; i++) {
      const u = o.units[i];
      if (!u.alive) continue;
      aliveUnits.push(u);
      if (u.kind === "mbt") mbtUnits.push(u);
    }

    const PRIO = { missile: 1.6, artillery: 1.5, mbt: 1.4, apc: 1.2, engineer: 1.05, scout: 0.95, drone: 0.8 };
    let primaryFocusId = -1;
    if (mbtUnits.length > 0 && o.contacts.length > 0) {
      let mx = 0, my = 0;
      for (const m of mbtUnits) { mx += m.x; my += m.y; }
      mx /= mbtUnits.length; my /= mbtUnits.length;
      let bestScore = -1;
      for (const c of o.contacts) {
        if (c.kind === "drone") continue;
        const dTiles = dist(mx, my, c.x, c.y) / FP;
        const sc = (PRIO[c.kind] || 1.0) * (1.85 - c.hpFrac / FP) / (1 + dTiles / 18);
        if (sc > bestScore) { bestScore = sc; primaryFocusId = c.id; }
      }
    }

    const orders = [];
    let sayText = null;
    if (tick === 60 && tick - lastSayTick >= 20) {
      sayText = "Iron Seraph: securing flank & recon";
      lastSayTick = tick;
    } else if (tick === 440 && centreOpenTick > 0 && tick - lastSayTick >= 20) {
      sayText = "Iron Seraph: pushing heavy centre";
      lastSayTick = tick;
    }

    let mbtOrdinal = 0;

    for (let i = 0; i < aliveUnits.length; i++) {
      const u = aliveUnits[i];
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // Initialize / update stuck state
      let um = unitMem.get(u.id);
      if (!um) {
        um = { stuckTicks: 0, evadeTicks: 0, evadeDir: 1, lastX: u.x, lastY: u.y };
        unitMem.set(u.id, um);
      }

      // Check incoming artillery danger
      let dodgeVec = null;
      if (o.incoming && o.incoming.length > 0 && o.canMove) {
        for (let k = 0; k < o.incoming.length; k++) {
          const inc = o.incoming[k];
          const dInc = dist(u.x, u.y, inc.x, inc.y);
          if (dInc < FP * 5.2) {
            const away = angleTo(inc.x, inc.y, u.x, u.y);
            dodgeVec = away;
            break;
          }
        }
      }

      // === DRONE LOGIC (Aerial recon + safe anti-air avoidance) ===
      if (u.kind === "drone") {
        if (o.canMove) {
          // Determine recon anchor: centre objective or unheld enemy flank or last enemy position
          let anchorX = objs[centreIdx] ? objs[centreIdx].x : (W * FP) / 2;
          let anchorY = objs[centreIdx] ? objs[centreIdx].y : (H * FP) / 2;
          if (tick < 220 && enemyFlankIdx >= 0) {
            anchorX = (objs[centreIdx].x * 0.65 + objs[enemyFlankIdx].x * 0.35);
            anchorY = (objs[centreIdx].y * 0.65 + objs[enemyFlankIdx].y * 0.35);
          } else if (o.contacts.length === 0) {
            // Sweep toward enemy flank or enemy spawn if map is dark
            const sweepPhase = Math.floor(tick / 260) % 3;
            if (sweepPhase === 1 && enemyFlankIdx >= 0) {
              anchorX = objs[enemyFlankIdx].x; anchorY = objs[enemyFlankIdx].y;
            } else if (sweepPhase === 2) {
              anchorX = (anchorX + enemySpawn[0]) * 0.5;
              anchorY = (anchorY + enemySpawn[1]) * 0.5;
            }
          }

          // Orbit around anchor with radius 14 tiles
          const orbitAng = ((tick * 12) & (FULL - 1)) * ANG_TO_RAD;
          let goalX = anchorX + Math.cos(orbitAng) * FP * 13;
          let goalY = anchorY + Math.sin(orbitAng) * FP * 13;

          // Repel strongly from any visible anti-air unit (scout, apc, missile, engineer, artillery MG)
          let repX = 0, repY = 0, danger = false;
          for (let k = 0; k < o.contacts.length; k++) {
            const c = o.contacts[k];
            const eSpec = rules.units[c.kind];
            const isAA = (eSpec.gun && eSpec.gun.antiAir) || c.kind === "missile" || (eSpec.secondary && eSpec.secondary.antiAir);
            if (!isAA) continue;
            const threatR = c.kind === "missile" ? 26 * FP : Math.max(eSpec.gun.maxRange || 0, eSpec.secondary ? eSpec.secondary.maxRange : 0) + 5.5 * FP;
            const dc = dist(u.x, u.y, c.x, c.y);
            if (dc < threatR && dc > 1) {
              danger = true;
              const push = (threatR - dc) / threatR;
              repX += ((u.x - c.x) / dc) * push * 25 * FP;
              repY += ((u.y - c.y) / dc) * push * 25 * FP;
            }
          }
          if (danger) {
            goalX = u.x + repX;
            goalY = u.y + repY;
          }
          // Keep inside map margins
          goalX = clampInt(goalX, 6 * FP, (W - 6) * FP);
          goalY = clampInt(goalY, 6 * FP, (H - 6) * FP);

          const want = angleTo(u.x, u.y, goalX, goalY);
          const diff = angDiff(u.heading, want);
          order.steer = clampInt((diff / spec.turnRate) * FP, -FP, FP);
          order.throttle = Math.abs(diff) > 1024 ? Math.round(FP * 0.5) : FP;
        }
        orders.push(order);
        continue;
      }

      // === GROUND UNITS (MBT & SCOUT) ===
      const isMbt = u.kind === "mbt";
      const myMbtIdx = isMbt ? mbtOrdinal++ : -1;

      // 2. Target selection
      let target = null;
      let targetShot = null;
      let bestTargetScore = -1e9;
      let targetDist = Infinity;

      for (let k = 0; k < o.contacts.length; k++) {
        const c = o.contacts[k];
        // MBTs have antiAir: false -> never waste ammo/turret on drones!
        if (!spec.gun.antiAir && rules.units[c.kind].air) continue;

        const d = dist(u.x, u.y, c.x, c.y);
        if (d > spec.gun.maxRange * 1.18) continue;

        const [lx, ly] = leadTarget(u, spec, c);
        const shot = checkDirectShot(u, spec, lx, ly, aliveUnits);
        let sc = (PRIO[c.kind] || 1.0) * (1.9 - c.hpFrac / FP) / (1 + (d / FP) / 16);
        if (u.kind === "scout" && c.kind === "drone") sc *= 2.4; // Scout shreds drones!
        if (c.id === primaryFocusId && isMbt) sc *= 1.35;
        if (d <= spec.gun.maxRange) sc += 2.0;
        if (shot.clear) sc += 4.0;
        else if (shot.friendlyBlocked) sc -= 1.0;

        if (sc > bestTargetScore) {
          bestTargetScore = sc;
          target = c;
          targetShot = shot;
          targetDist = d;
        }
      }

      // 3. Macro objective assignment
      let goalObjIdx = centreIdx;
      const myFlank = myFlankIdx >= 0 ? objs[myFlankIdx] : null;
      const enemyFlank = enemyFlankIdx >= 0 ? objs[enemyFlankIdx] : null;
      const centreObj = objs[centreIdx];

      const myFlankHeld = myFlank && myFlank.owner === side && myFlank.state === "held";
      const centreHeld = centreObj && centreObj.owner === side && centreObj.state === "held";
      const enemyFlankHeld = enemyFlank && enemyFlank.owner === side && enemyFlank.state === "held";

      if (u.kind === "scout") {
        // Scout caps friendly flank first, then pushes enemy flank or contests centre
        if (myFlank && !myFlankHeld) {
          goalObjIdx = myFlankIdx;
        } else if (tick >= centreOpenTick - 60 && !centreHeld && mbtUnits.length === 0) {
          goalObjIdx = centreIdx;
        } else if (enemyFlank && !enemyFlankHeld) {
          goalObjIdx = enemyFlankIdx;
        } else if (!centreHeld) {
          goalObjIdx = centreIdx;
        } else {
          goalObjIdx = objs.length; // press toward enemy spawn
        }
      } else if (isMbt) {
        if (u.ammo === 0 && tick < (rules.maxTicks - 1000)) {
          // Out of ammo: if close to spawn resupply, else hold centre as armor
          if (dist(u.x, u.y, mySpawn[0], mySpawn[1]) < 26 * FP) {
            goalObjIdx = objs.length + 1; // own spawn
          } else {
            goalObjIdx = centreIdx;
          }
        } else if (tick < centreOpenTick - 120) {
          // Deployment phase: MBT #0 secures friendly flank if unheld, MBT #1 stages near centre
          if (myMbtIdx === 0 && myFlank && !myFlankHeld && aliveUnits.every(x => x.kind !== "scout")) {
            goalObjIdx = myFlankIdx;
          } else {
            goalObjIdx = centreIdx;
          }
        } else {
          // Main battle phase: dominate centre (weight 4 / bridge 3!)
          if (!centreHeld) {
            goalObjIdx = centreIdx;
          } else if (myMbtIdx === 0 && myFlank && !myFlankHeld) {
            goalObjIdx = myFlankIdx;
          } else if (myMbtIdx === 0 && enemyFlank && !enemyFlankHeld) {
            goalObjIdx = enemyFlankIdx;
          } else {
            goalObjIdx = centreIdx;
          }
        }
      }

      // Compute goal coordinates
      let goalX, goalY;
      if (goalObjIdx < objs.length) {
        goalX = objs[goalObjIdx].x;
        goalY = objs[goalObjIdx].y;
      } else if (goalObjIdx === objs.length) {
        goalX = enemySpawn[0]; goalY = enemySpawn[1];
      } else {
        goalX = mySpawn[0]; goalY = mySpawn[1];
      }

      // Check if we are already inside our assigned objective
      const inAssignedObj = (goalObjIdx < objs.length) && (dist(u.x, u.y, goalX, goalY) < (objs[goalObjIdx].radius * 0.72));

      // 4. Weapons: Aim & Fire
      let haltToFire = false;
      if (target) {
        const [lx, ly] = leadTarget(u, spec, target);
        order.aimAt = [lx, ly];
        const aimAng = angleTo(u.x, u.y, lx, ly);
        const aimErr = Math.abs(angDiff(u.turret, aimAng));
        const inRange = targetDist <= spec.gun.maxRange * 0.99;

        // Ammo conservation for low MBT ammo
        const ammoOk = (!isMbt) || (u.ammo < 0) || (u.ammo > 4) || (targetDist <= spec.gun.maxRange * 0.80);

        // Halt-to-fire precision for MBTs when clear shot & reload almost ready!
        if (isMbt && targetShot.clear && inRange && ammoOk && u.reload <= 10 && !dodgeVec) {
          haltToFire = true;
        }

        // Fire when clear, aimed, reloaded, and (for MBT) steady enough to minimize dispersion
        const steady = (!isMbt) || (Math.abs(u.speed) < spec.maxSpeed * 0.28) || (targetDist < spec.gun.maxRange * 0.45);
        if (u.reload === 0 && inRange && targetShot.clear && !targetShot.friendlyBlocked && aimErr <= spec.gun.aimTolerance && ammoOk && steady) {
          order.fire = true;
        }
      } else {
        // Pre-aim turret toward closest remembered enemy or centre / enemy spawn
        let preX = enemySpawn[0], preY = enemySpawn[1];
        let bestMemD = Infinity;
        for (const m of contactMem.values()) {
          if (m.kind === "drone" && !spec.gun.antiAir) continue;
          const dm = dist(u.x, u.y, m.x, m.y);
          if (dm < bestMemD) { bestMemD = dm; preX = m.x; preY = m.y; }
        }
        order.aimAt = [clampInt(preX, 0, W * FP), clampInt(preY, 0, H * FP)];
      }

      // 5. Movement & Positioning
      if (o.canMove) {
        // Update stuck detector
        const moved = dist(u.x, u.y, um.lastX, um.lastY);
        um.lastX = u.x; um.lastY = u.y;
        if (u.blocked) {
          um.stuckTicks += 2;
        } else if (moved < FP * 0.015 && !haltToFire && !inAssignedObj) {
          um.stuckTicks += 1;
        } else {
          um.stuckTicks = Math.max(0, um.stuckTicks - 2);
        }
        if (um.stuckTicks >= 12 && um.evadeTicks === 0) {
          um.evadeTicks = 14;
          um.evadeDir = ((u.id + tick) & 1) ? 1 : -1;
          um.stuckTicks = 0;
        }

        if (dodgeVec !== null) {
          // Urgent artillery dodge
          const want = getSafeHeading(u.x, u.y, dodgeVec, 1.8);
          const diff = angDiff(u.heading, want);
          order.steer = clampInt((diff / spec.turnRate) * FP, -FP, FP);
          order.throttle = Math.abs(diff) > 1024 ? Math.round(FP * 0.3) : FP;
        } else if (um.evadeTicks > 0) {
          // Unstick maneuver: back out and turn
          um.evadeTicks--;
          order.throttle = -FP;
          order.steer = um.evadeDir * FP;
        } else if (haltToFire) {
          // Stop dead for 0-degree ballistic dispersion!
          order.throttle = 0;
          // Only angle hull if reload > 4 so hull stops turning before shot fires!
          if (u.reload > 5 && target) {
            const threatAng = angleTo(u.x, u.y, target.x, target.y);
            const hullErr = angDiff(u.heading, threatAng);
            if (Math.abs(hullErr) > 360) {
              order.steer = clampInt((hullErr / spec.turnRate) * FP, -FP, FP);
            } else {
              order.steer = 0;
            }
          } else {
            order.steer = 0;
          }
        } else if (target && targetShot && targetShot.friendlyBlocked) {
          // Sidestep perpendicular to clear friendly line of fire
          const perp = (angleTo(u.x, u.y, target.x, target.y) + ((u.id & 1) ? 1024 : -1024)) & (FULL - 1);
          const want = getSafeHeading(u.x, u.y, perp, 1.8);
          const diff = angDiff(u.heading, want);
          order.steer = clampInt((diff / spec.turnRate) * FP, -FP, FP);
          order.throttle = Math.abs(diff) > 800 ? Math.round(FP * 0.3) : FP;
        } else if (u.kind === "scout" && target && target.kind === "mbt" && targetDist < 17 * FP && !inAssignedObj) {
          // Scout kites heavy MBT tangentially instead of suiciding head-on
          const kiteAng = (angleTo(target.x, target.y, u.x, u.y) + 512) & (FULL - 1);
          const want = getSafeHeading(u.x, u.y, kiteAng, 1.8);
          const diff = angDiff(u.heading, want);
          order.steer = clampInt((diff / spec.turnRate) * FP, -FP, FP);
          order.throttle = FP;
        } else if (inAssignedObj) {
          // Hold objective & present front armor toward nearest threat or enemy spawn
          const faceX = target ? target.x : enemySpawn[0];
          const faceY = target ? target.y : enemySpawn[1];
          const threatAng = angleTo(u.x, u.y, faceX, faceY);
          const hullErr = angDiff(u.heading, threatAng);
          order.throttle = 0;
          if (Math.abs(hullErr) > 220 && (!isMbt || u.reload > 6)) {
            order.steer = clampInt((hullErr / spec.turnRate) * FP, -FP, FP);
          } else {
            order.steer = 0;
          }
        } else {
          // Follow precomputed weighted Dijkstra flow field
          const field = flowDist[goalObjIdx] || flowDist[centreIdx];
          let want = flowHeading(field, u.x, u.y, goalX, goalY);

          // Friendly ground collision separation (prevents spawn/bridge deadlocks)
          let sepX = 0, sepY = 0;
          for (let j = 0; j < aliveUnits.length; j++) {
            const f = aliveUnits[j];
            if (f.id === u.id || rules.units[f.kind].air) continue;
            const df = dist(u.x, u.y, f.x, f.y);
            if (df < 2.6 * FP && df > 1) {
              const push = (2.6 * FP - df) / (2.6 * FP);
              sepX += ((u.x - f.x) / df) * push;
              sepY += ((u.y - f.y) / df) * push;
            }
          }
          if (sepX !== 0 || sepY !== 0) {
            const wRad = want * ANG_TO_RAD;
            const bx = Math.cos(wRad) + sepX * 1.15;
            const by = Math.sin(wRad) + sepY * 1.15;
            want = Math.round(Math.atan2(by, bx) * RAD_TO_ANG) & (FULL - 1);
          }

          want = getSafeHeading(u.x, u.y, want, 1.4);
          const diff = angDiff(u.heading, want);
          order.steer = clampInt((diff / spec.turnRate) * FP, -FP, FP);

          // Smooth speed control around sharp turns; scout waits 0 ticks, MBT slows slightly if rear-blocked at spawn
          if (Math.abs(diff) > 900) {
            order.throttle = Math.round(FP * 0.15);
          } else if (Math.abs(diff) > 450) {
            order.throttle = Math.round(FP * 0.65);
          } else {
            order.throttle = FP;
          }
        }
      }

      orders.push(order);
    }

    return sayText ? { units: orders, say: sayText } : { units: orders };
  },
};
