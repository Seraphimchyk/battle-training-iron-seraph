#!/usr/bin/env node
// Reproducible Season 3 benchmark runner for Iron Seraph on battle.training
import { existsSync, mkdirSync, writeFileSync } from "node:fs";
import { spawnSync } from "node:child_process";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const __dirname = dirname(fileURLToPath(import.meta.url));
const root = join(__dirname, "..");
const cacheDir = join(root, ".sdk-cache");
mkdirSync(cacheDir, { recursive: true });

const sdkFiles = [
  ["arena-sim.mjs", "https://api.battle.training/sdk/arena-sim.mjs"],
  ["local-test.mjs", "https://api.battle.training/sdk/local-test.mjs"],
];

for (const [name, url] of sdkFiles) {
  const dst = join(cacheDir, name);
  if (!existsSync(dst)) {
    console.log(`Downloading ${name} from ${url}...`);
    const res = await fetch(url, { headers: { "User-Agent": "IronSeraphBench/1.0" } });
    if (!res.ok) throw new Error(`Failed to fetch ${url}: HTTP ${res.status}`);
    writeFileSync(dst, await res.text(), "utf8");
  }
}

const extraArgs = process.argv.slice(2);
const defaultArgs = extraArgs.length > 0
  ? extraArgs
  : ["--rules", "s3", "--seeds", "8", "--vs", "brawler,holder,random,hunter", "--profile"];

const child = spawnSync(
  process.execPath,
  [join(cacheDir, "local-test.mjs"), join(root, "src", "iron-seraph.js"), ...defaultArgs],
  { stdio: "inherit" }
);
process.exit(child.status ?? 1);
