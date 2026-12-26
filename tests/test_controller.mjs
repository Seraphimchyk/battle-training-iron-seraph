import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";

const __dirname = dirname(fileURLToPath(import.meta.url));
const CONTROLLER_SRC = readFileSync(join(__dirname, "..", "src", "iron-seraph.js"), "utf8");
const FP = 65536;

function loadController() {
  delete globalThis.controller;
  new Function(CONTROLLER_SRC)();
  assert.ok(globalThis.controller, "controller must attach to globalThis.controller");
  return globalThis.controller;
}

function makeRules() {
  return {
    version: "s3.0.1",
    season: "s3",
    tickHz: 20,
    maxTicks: 4800,
    width: 32,
    height: 32,
    terrainSpeed: { 0: 65536, 1: 32768, 2: 0, 3: 39322, 4: 0, 5: 104858, 6: 0, 7: 65536, 8: 0 },
    forestStopsShellsAfter: 4,
    friendlyFire: true,
    airCannotCapture: true,
    objectives: { centreOpensAt: 500 },
    draft: {
      roster: ["scout", "mbt", "artillery", "drone", "missile", "engineer", "apc"],
      costs: { scout: 2, mbt: 4, artillery: 4, drone: 2, missile: 4, engineer: 3, apc: 3 },
      budget: 12,
      min: 3,
      max: 5,
      minArmed: 1,
    },
    units: {
      scout: {
        kind: "scout", hp: 60, maxSpeed: 19661, turnRate: 102, turretRate: 102, eyeHeight: 6, radius: 29491,
        gun: { mode: "direct", damage: 8, minRange: 0, maxRange: 1179648, reload: 20, shellSpeed: 131072, aimTolerance: 102, antiAir: true },
      },
      mbt: {
        kind: "mbt", hp: 160, maxSpeed: 11469, turnRate: 34, turretRate: 51, eyeHeight: 5, radius: 39322, ammo: 18,
        gun: { mode: "direct", damage: 45, minRange: 0, maxRange: 1966080, reload: 80, shellSpeed: 196608, aimTolerance: 12.75, antiAir: false },
      },
      drone: {
        kind: "drone", hp: 30, maxSpeed: 22938, turnRate: 137, turretRate: 0, eyeHeight: 40, radius: 26214, air: true,
        gun: { mode: "none", damage: 0, minRange: 0, maxRange: 0, reload: 0, shellSpeed: 0, aimTolerance: 0 },
      },
    },
  };
}

function makeHello(rules) {
  const W = 32, H = 32;
  const terrain = new Array(W * H).fill(0);
  const heights = new Array(W * H).fill(10);
  const ground = new Array(W * H).fill(10);
  // Put a building wall (class 8) across x=16 from y=8..20 with roof height 50
  for (let y = 8; y <= 20; y++) {
    terrain[y * W + 16] = 8;
    heights[y * W + 16] = 50;
  }
  return {
    side: 0,
    seed: 42,
    rules,
    draft: rules.draft,
    map: {
      width: W,
      height: H,
      family: "city",
      terrain,
      heights,
      ground,
      fog: new Array(W * H).fill(0),
      spawns: [[4, 16], [28, 16]],
    },
    objectives: [
      { x: 16 * FP, y: 16 * FP, radius: 5 * FP, weight: 4, owner: null, state: "empty" },
      { x: 8 * FP, y: 8 * FP, radius: 5 * FP, weight: 2, owner: null, state: "empty" },
      { x: 24 * FP, y: 24 * FP, radius: 5 * FP, weight: 2, owner: null, state: "empty" },
    ],
  };
}

test("draft returns a legal Season 3 12-point squad with anti-air and recon", () => {
  const c = loadController();
  const rules = makeRules();
  const h = makeHello(rules);
  const pick = c.draft(h);
  assert.ok(Array.isArray(pick), "draft must return an array");
  assert.ok(pick.length >= rules.draft.min && pick.length <= rules.draft.max, "draft size within bounds");
  const cost = pick.reduce((sum, k) => sum + rules.draft.costs[k], 0);
  assert.ok(cost <= rules.draft.budget, `draft cost ${cost} exceeds budget ${rules.draft.budget}`);
  assert.deepEqual(pick, ["mbt", "mbt", "drone", "scout"]);
});

test("all emitted order coordinates, throttles, and steers are finite integers", () => {
  const c = loadController();
  const rules = makeRules();
  const h = makeHello(rules);
  c.hello(h);

  const res = c.tick({
    tick: 100,
    side: 0,
    canMove: true,
    units: [
      { id: 1, side: 0, kind: "mbt", x: 5 * FP, y: 16 * FP, heading: 0, turret: 0, speed: 0, hp: 160, maxHp: 160, reload: 0, alive: true, ammo: 18, blocked: false },
      { id: 2, side: 0, kind: "scout", x: 7 * FP, y: 14 * FP, heading: 0, turret: 0, speed: 0, hp: 60, maxHp: 60, reload: 0, alive: true, ammo: -1, blocked: false },
      { id: 3, side: 0, kind: "drone", x: 9 * FP, y: 16 * FP, heading: 0, turret: 0, speed: 0, hp: 30, maxHp: 30, reload: 0, alive: true, ammo: -1, blocked: false },
    ],
    contacts: [
      { id: 10, kind: "mbt", x: 14 * FP, y: 16 * FP, heading: 2048, speed: 5000, hpFrac: 65536, seenBy: [3] },
    ],
    incoming: [],
    objectives: h.objectives,
    smokes: [],
    mines: [],
    lastRefused: [],
  });

  assert.equal(res.units.length, 3);
  for (const ord of res.units) {
    assert.ok(Number.isInteger(ord.id));
    if (ord.throttle !== undefined) {
      assert.ok(Number.isInteger(ord.throttle), "throttle must be int");
      assert.ok(ord.throttle >= -FP && ord.throttle <= FP);
    }
    if (ord.steer !== undefined) {
      assert.ok(Number.isInteger(ord.steer), "steer must be int");
      assert.ok(ord.steer >= -FP && ord.steer <= FP);
    }
    if (ord.aimAt !== undefined) {
      assert.ok(Number.isInteger(ord.aimAt[0]) && Number.isInteger(ord.aimAt[1]), "aimAt must be int pair");
    }
  }
});

test("MBT suppresses fire when a friendly ground unit blocks the line of fire", () => {
  const c = loadController();
  const rules = makeRules();
  const h = makeHello(rules);
  c.hello(h);

  const res = c.tick({
    tick: 600,
    side: 0,
    canMove: true,
    units: [
      // MBT at x=5, y=16 aiming east (turret=0)
      { id: 1, side: 0, kind: "mbt", x: 5 * FP, y: 16 * FP, heading: 0, turret: 0, speed: 0, hp: 160, maxHp: 160, reload: 0, alive: true, ammo: 18, blocked: false },
      // Friendly scout directly in line of fire at x=9, y=16
      { id: 2, side: 0, kind: "scout", x: 9 * FP, y: 16 * FP, heading: 0, turret: 0, speed: 0, hp: 60, maxHp: 60, reload: 0, alive: true, ammo: -1, blocked: false },
    ],
    contacts: [
      // Enemy MBT directly east at x=13, y=16
      { id: 11, kind: "mbt", x: 13 * FP, y: 16 * FP, heading: 2048, speed: 0, hpFrac: 65536, seenBy: [1, 2] },
    ],
    incoming: [],
    objectives: h.objectives,
    smokes: [],
    mines: [],
    lastRefused: [],
  });

  const mbtOrder = res.units.find(u => u.id === 1);
  assert.notEqual(mbtOrder.fire, true, "MBT must NOT fire through a friendly ground hull");
});

test("MBT does not waste main cannon shells on airborne drones, while Scout engages them", () => {
  const c = loadController();
  const rules = makeRules();
  const h = makeHello(rules);
  c.hello(h);

  const res = c.tick({
    tick: 600,
    side: 0,
    canMove: true,
    units: [
      { id: 1, side: 0, kind: "mbt", x: 5 * FP, y: 10 * FP, heading: 0, turret: 0, speed: 0, hp: 160, maxHp: 160, reload: 0, alive: true, ammo: 18, blocked: false },
      { id: 2, side: 0, kind: "scout", x: 5 * FP, y: 16 * FP, heading: 0, turret: 0, speed: 0, hp: 60, maxHp: 60, reload: 0, alive: true, ammo: -1, blocked: false },
    ],
    contacts: [
      { id: 20, kind: "drone", x: 11 * FP, y: 16 * FP, heading: 2048, speed: 0, hpFrac: 65536, seenBy: [1, 2] },
    ],
    incoming: [],
    objectives: h.objectives,
    smokes: [],
    mines: [],
    lastRefused: [],
  });

  const mbtOrder = res.units.find(u => u.id === 1);
  const scoutOrder = res.units.find(u => u.id === 2);
  assert.notEqual(mbtOrder.fire, true, "MBT (antiAir: false) must not fire at drones");
  assert.equal(scoutOrder.fire, true, "Scout (antiAir: true) must engage aimed drone in range");
});

test("MBT does not fire through Season 3 building walls (terrain class 8)", () => {
  const c = loadController();
  const rules = makeRules();
  const h = makeHello(rules);
  c.hello(h);

  const res = c.tick({
    tick: 600,
    side: 0,
    canMove: true,
    units: [
      // MBT at x=12, y=14; building wall is at x=16 (height 50); enemy is behind it at x=20, y=14
      { id: 1, side: 0, kind: "mbt", x: 12 * FP, y: 14 * FP, heading: 0, turret: 0, speed: 0, hp: 160, maxHp: 160, reload: 0, alive: true, ammo: 18, blocked: false },
    ],
    contacts: [
      { id: 30, kind: "mbt", x: 20 * FP, y: 14 * FP, heading: 2048, speed: 0, hpFrac: 65536, seenBy: [1] },
    ],
    incoming: [],
    objectives: h.objectives,
    smokes: [],
    mines: [],
    lastRefused: [],
  });

  const mbtOrder = res.units.find(u => u.id === 1);
  assert.notEqual(mbtOrder.fire, true, "MBT must not waste ammo shooting into a building wall");
});
