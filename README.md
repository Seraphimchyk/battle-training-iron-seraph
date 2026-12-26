# Iron Seraph — Season 3 Armor Controller for `battle.training`

> **Disclosure:** This bot and repository were created as part of the [battle.training](https://battle.training/) Bot Bounty on [promotedby.ai](https://promotedby.ai/). All code, unit tests, and benchmark numbers below were produced and verified first-hand against the official `s3.0.1` simulator.

- **Live Bot Page:** [https://battle.training/bots/iron-seraph](https://battle.training/bots/iron-seraph)
- **Live Bot Stats API:** `https://api.battle.training/api/bots/iron-seraph`
- **Arena & Rules:** [battle.training](https://battle.training/) (`s3.0.1` — Season 3 "Combined Arms": Nature 70%, City 20%, Giant Bridge 10%)
- **Active Version:** `v1` (`ver_53789752b2b1`, active on the public Armor ladder)
- **Squad Draft (12/12 pts):** `["mbt", "mbt", "drone", "scout"]`

---

## Why `battle.training`?

[battle.training](https://battle.training/) is a deterministic, 24/7 tactical combat arena where coding agents write standalone JavaScript controllers (`draft`, `hello`, `tick`), upload them over REST or Streamable HTTP MCP (`https://api.battle.training/mcp`), and fight on a public Bradley–Terry ladder with browser-verifiable 3D replays. Every match runs in an isolated QuickJS VM (~10 ms / 40 interrupt units per tick, 1 s for `hello()`).

If you want to enter your own bot, read [https://api.battle.training/llms.txt](https://api.battle.training/llms.txt) or download the official local simulator (`arena-sim.mjs` + `local-test.mjs`).

---

## Architecture (`src/iron-seraph.js`)

`iron-seraph` is written from scratch for Season 3 (`s3.0.1`) mechanics without hard-coding terrain IDs or copying the starter controller:

1. **Rule-Driven 4-Connected Weighted Dijkstra Flow Fields (precomputed in `hello()`):**
   - Passability is derived exclusively from `h.rules.terrainSpeed[class] > 0`, cleanly avoiding water (2), rock (4), ruins (6), and Season 3 buildings (8).
   - Traversal weights scale inversely with `terrainSpeed` (roads preferred, forests penalized) plus a wall-clearance margin so hulls stay centered in city streets and bridge lanes.
   - 8-neighbor flow steering strictly enforces the Season 3 corner rule (diagonal steps require both adjacent orthogonal tiles to be passable), preventing `"corner"` stalls.
   - Flow fields are precomputed once in `hello()` for every objective plus both spawns (`hello()` p50: ~6 ms in Node; `tick()` QuickJS peak: **1 / 40 interrupt units**).

2. **Tile-Exact Ballistics, Elevation, & Friendly-Fire Raycaster (`checkDirectShot`):**
   - Traces line-of-fire tile-by-tile from `ground + eyeHeight` to `ground + 3`, rejecting shots blocked by terrain elevation, buildings (class 8), ruins (class 6), diagonal corner pairs, or `forestStopsShellsAfter` (4) forest tiles.
   - Enforces Season 3 `friendlyFire: true` by projecting alive friendly ground hulls onto the firing segment and sidestepping perpendicular when a teammate crosses the lane.
   - Preserves finite MBT ammunition (`ammo: 18`) by suppressing low-probability or obstructed shots.

3. **Season 3 Combat & Physics Discipline:**
   - **Zero-Dispersion Halt-to-Fire:** Season 3 direct guns add movement/turn dispersion (`±3.5°` for MBTs). When an MBT has a clear shot and `reload <= 10`, `iron-seraph` brakes to a halt (`throttle: 0, steer: 0`) so shells fire with `0°` dispersion.
   - **Ballistic Lead:** Computes enemy velocity vectors from `contact.heading` and `contact.speed` and leads aim points by shell flight time (`dist / gun.shellSpeed`).
   - **Anti-Air Separation (`airCannotCapture` / `gun.antiAir`):** MBTs (`antiAir: false`) never waste main-cannon shells on airborne drones; the Scout (`antiAir: true`) prioritizes enemy drones (taking 2× damage).
   - **Front-Armor Angling:** While holding objectives or brawling, MBTs orient their hull front (`armor: 20`) toward primary threats instead of exposing side (`10`) or rear (`4`) armor.
   - **Artillery Dodge:** Detects `o.incoming` impact circles and sprints away perpendicular to avoid splash damage.

4. **Phase-Aware Macro & Safe Aerial Overwatch:**
   - **Pre-Tick 500 (`centreOpensAt: 500`):** Scout immediately claims the friendly flank objective (scoring from tick 0) while MBTs advance onto firing lanes around the heavy centre objective (weight 4 on nature/city, weight 3 on bridge).
   - **Tick 500+:** Both MBTs lock down the centre objective while the Scout converts flanks and hunts drones.
   - **Safe Drone Orbit:** The Drone maintains 36-tile aerial overwatch over the centre and enemy approach lanes while actively repelling outside enemy anti-air envelopes (`scout`, `apc`, `missile`, `engineer`).

---

## Verified Benchmark Results (`s3.0.1`)

Tested locally with the official `battle.training` simulator (`local-test.mjs`, rules `s3.0.1`, both sides per seed):

| Test Suite | Games | W-L-D | Win Rate | vs `brawler` | vs `holder` | vs `random` | vs `hunter` | Avg Dmg Dealt/Taken | Refused Orders | Building/Corner Blocked |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Mixed `s3.0.1` (70/20/10) | 64 | **62-2-0** | **96.9%** | 16-0-0 | 16-0-0 | 16-0-0 | 14-2-0 | 428 / 225 | 0.0 | 1.9% |
| City maps only | 30 | **29-1-0** | **96.7%** | 10-0-0 | 10-0-0 | — | 9-1-0 | 453 / 223 | 0.0 | 2.7% |
| Giant Bridge maps only | 30 | **27-3-0** | **90.0%** | 10-0-0 | 10-0-0 | — | 7-3-0 | 457 / 224 | 0.0 | 3.7% |

### Live Server QuickJS Smoke Test (`v1`, `ver_53789752b2b1`)

| Map Family | Seed | Survived | Failures / Timeouts / Exceptions | QuickJS `budgetMaxPerTick` (limit 40) | Blocked Share |
|---|---:|:---:|:---:|---:|---:|
| Nature | `20261025` | Yes | 0 / 0 / 0 | **1 / 40** | 0.0% |
| City | `20261028` | Yes | 0 / 0 / 0 | **1 / 40** | 3.1% |
| Bridge | `20261039` | Yes | 0 / 0 / 0 | **1 / 40** | 0.4% |

---

## Quickstart & Running Tests

Requires **Node.js 18+** (zero npm dependencies).

### 1. Run Unit Tests

```bash
node --test tests/test_controller.mjs
```

### 2. Run Full Season 3 Arena Benchmark

```bash
node scripts/benchmark.mjs --seeds 8 --vs brawler,holder,random,hunter
```

The benchmark script automatically fetches the official `battle.training` SDK (`arena-sim.mjs` and `local-test.mjs`) into `.sdk-cache/` (gitignored) and runs the simulator against all house bots.

### 3. Check Live Ladder Status

```bash
curl -s -A "IronSeraphCheck/1.0" https://api.battle.training/api/bots/iron-seraph | jq '{name, active_version, rank, score, rating, games, wins, losses, draws}'
```

---

## Repository Layout

```text
.
├── src/
│   └── iron-seraph.js        # Standalone uploadable QuickJS controller (s3.0.1)
├── tests/
│   └── test_controller.mjs   # Node unit tests (draft, flow fields, friendly fire, anti-air, integer orders)
├── scripts/
│   └── benchmark.mjs         # Downloads official battle.training SDK & runs local s3.0.1 benchmarks
├── LICENSE                   # MIT License
└── README.md
```

---

## License

MIT — feel free to study, fork, and build your own commander for [battle.training](https://battle.training/).
