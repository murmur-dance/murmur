// The identity check's wasm side (#57): `bin/trace.rs` for the wasm build, through the same exported calls, printing the
// same text. Node only, no packages. The wasm is instantiated with no imports, so a build that needs any fails here.
// Usage: node trace.mjs <file.wasm> <scenario> <seed> <steps> [key=value ...] [@step:key=value ...]
import { readFileSync } from 'node:fs';

const die = (m) => { process.stderr.write(`trace.mjs: ${m}\n`); process.exit(2); };
const [file, ...a] = process.argv.slice(2);
if (!file || a.length < 3) die('usage: node trace.mjs <file.wasm> <scenario> <seed> <steps> [key=value ...] [@step:key=value ...]');
const u32 = (s) => { if (!/^[0-9]+$/.test(s) || Number(s) > 4294967295) die(`not a u32: ${s}`); return Number(s); };
const [scenario, seed, steps] = [u32(a[0]), u32(a[1]), u32(a[2])];
const sets = a.slice(3).map((s) => {
  const m = /^(?:@([0-9]+):)?([0-9]+)=(.+)$/.exec(s);
  if (!m || Number.isNaN(Number(m[3]))) die(`bad set: ${s}`);
  return { at: m[1] === undefined ? null : Number(m[1]), k: Number(m[2]), v: Number(m[3]) };
});

const mod = new WebAssembly.Module(readFileSync(file));
const { exports: e } = new WebAssembly.Instance(mod, {});
const LEN = 28;
const info = new TextDecoder().decode(new Uint8Array(e.memory.buffer, e.sim_info_ptr(), e.sim_info_len()));
const h = e.sim_new(scenario, seed);
if (h === 0) die(`unknown scenario ${scenario}`);
const apply = (at) => {
  for (const s of sets) {
    if (s.at === at) {
      const r = e.sim_set(h, s.k, s.v);
      if (r !== 0) die(`sim_set(${s.k}, ${s.v}) = ${r}`);
    }
  }
};
const ptr = e.sim_alloc(LEN);
const out = [info, `case ${a.join(' ')}`];
const line = (k) => {
  const n = e.sim_state(h, ptr, LEN);
  if (n !== LEN) die(`sim_state = ${n}`);
  const row = new Uint32Array(e.memory.buffer, ptr, LEN); // a fresh view: memory may have grown
  let s = String(k);
  for (const x of row) s += ' ' + x.toString(16).padStart(8, '0');
  out.push(s);
};
apply(null);
line(0);
for (let k = 0; k < steps; k++) {
  apply(k);
  if (e.sim_step(h, 1) !== 1) die('sim_step failed');
  line(k + 1);
}
process.stdout.write(out.join('\n') + '\n');
