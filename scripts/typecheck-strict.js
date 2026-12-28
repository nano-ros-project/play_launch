#!/usr/bin/env node
// TypeScript `strict`, one file at a time (phase 105 W2, #57).
//
// `tsconfig.json` checks the web UI without `strict`, because 810 strict
// errors stood across the files when this started. `strict` cannot be turned
// on per file in a tsconfig (a file's imports are checked with it), so this
// runs `tsc --strict` over the whole program and judges the output by file:
//
// - a file listed in scripts/strict-files.txt must have no strict error;
// - a file not listed that has none must be added (the list only grows);
// - the strict errors in the files not yet listed are counted and printed,
//   so each wave shows the number falling. The count is not a gate.

const { spawnSync } = require('child_process');
const fs = require('fs');
const path = require('path');

const ROOT = path.join(__dirname, '..');
const JS = 'src/play_launch/src/web/assets/js/';
const LIST = path.join(__dirname, 'strict-files.txt');

const listed = new Set(
    fs.readFileSync(LIST, 'utf8')
        .split('\n')
        .map((l) => l.replace(/#.*/, '').trim())
        .filter(Boolean),
);
const all = fs.readdirSync(path.join(ROOT, JS), { recursive: true })
    .filter((f) => f.endsWith('.js'))
    .filter((f) => !f.split(path.sep).includes('vendor'))
    .map((f) => f.split(path.sep).join('/'));

const tsc = path.join(ROOT, 'node_modules/.bin/tsc');
const run = spawnSync(tsc, ['--noEmit', '--strict', '-p', ROOT], { encoding: 'utf8' });
if (run.error) {
    console.error(`typecheck-strict: cannot run ${tsc}: ${run.error.message}`);
    process.exit(2);
}
/** @type {Map<string, string[]>} */
const errors = new Map();
for (const line of run.stdout.split('\n')) {
    const m = line.match(/^(.+?)\(\d+,\d+\): error TS\d+/);
    if (!m) continue;
    const file = m[1].startsWith(JS) ? m[1].slice(JS.length) : m[1];
    if (!errors.has(file)) errors.set(file, []);
    errors.get(file).push(line);
}

let failed = false;
for (const file of listed) {
    if (!all.includes(file)) {
        console.error(`typecheck-strict: ${file} is listed but does not exist`);
        failed = true;
    }
    for (const line of errors.get(file) || []) {
        console.error(line);
        failed = true;
    }
}
const unlisted = all.filter((f) => !listed.has(f));
for (const file of unlisted.filter((f) => !errors.has(f))) {
    console.error(`typecheck-strict: ${file} has no strict error; add it to scripts/strict-files.txt`);
    failed = true;
}
const left = unlisted.reduce((n, f) => n + (errors.get(f) || []).length, 0);
const others = [...errors.keys()].filter((f) => !all.includes(f));
for (const file of others) {
    for (const line of errors.get(file)) console.error(line);
    failed = true;
}
console.log(
    `typecheck-strict: ${listed.size} of ${all.length} files strict; ` +
        `${left} strict error(s) in the ${unlisted.length} others`,
);
process.exit(failed ? 1 : 0);
