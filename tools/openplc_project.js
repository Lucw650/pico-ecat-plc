// Turns a project of the OpenPLC Editor into plain .st files for tools/st_flash.sh.
// Called by tools/openplc_flash.sh. The project itself is only read, never changed.
// Usage: node openplc_project.js [--ladder] <project folder> <output folder> <library folder>...
//
//   pous/**/*.st       copied as they are (line numbers in messages stay correct)
//   datatypes/*.dt     copied as <name>.dt.st: they already hold TYPE ... END_TYPE
//   project.json       tasks, instances and global variables -> openplc_config.st
//   pous/**/*.ld       ladder, only with --ladder (the editor has made C++ of the project): not
//                      copied, <output folder>/editor_cpp tells that this C++ must be used
//
// What the firmware cannot do, or this script does not know, is an error: the board must
// not do something else than the editor shows without telling so.
const fs = require('fs');
const path = require('path');

const args = process.argv.slice(2);
const ladderOk = args[0] === '--ladder' && !!args.shift();
const [projDir, outDir, ...libDirs] = args;
const errors = [], notes = [];
const IDENT = /^[A-Za-z_]\w*$/;
const MIN_TASK_MS = 1;                   // PLC_TICK_MIN_US in firmware/plc_config.h

// All files under dir (relative to the project), sorted.
function walk(rel) {
  const dir = path.join(projDir, rel);
  if (!fs.existsSync(dir)) return [];
  return fs.readdirSync(dir, { withFileTypes: true }).sort((a, b) => (a.name < b.name ? -1 : 1))
    .flatMap((e) => (e.isDirectory() ? walk(`${rel}/${e.name}`) : [`${rel}/${e.name}`]));
}
const read = (rel) => fs.readFileSync(path.join(projDir, rel), 'utf-8').replace(/^\uFEFF/, '');
const code = (s) => s.replace(/\(\*[\s\S]*?\*\)|\/\*[\s\S]*?\*\/|\/\/[^\n]*|'(?:\$[\s\S]|[^'$\n])*'/g, ' ');
function write(rel, text) {
  const f = path.join(outDir, rel);
  fs.mkdirSync(path.dirname(f), { recursive: true });
  fs.writeFileSync(f, text);
}

// T#1s500ms -> 1500; null = not a time.
function timeMs(s) {
  const m = /^\s*(?:T|TIME)#((?:\d+(?:\.\d+)?(?:ms|us|ns|d|h|m|s)_?)+)\s*$/i.exec(s || '');
  if (!m) return null;
  const unit = { d: 86400000, h: 3600000, m: 60000, s: 1000, ms: 1, us: 1e-3, ns: 1e-6 };
  let ms = 0;
  for (const [, n, u] of m[1].matchAll(/(\d+(?:\.\d+)?)(ms|us|ns|d|h|m|s)/gi)) ms += n * unit[u.toLowerCase()];
  return ms;
}

function main() {
  let project;
  try { project = JSON.parse(read('project.json')); } catch (e) {
    errors.push(`project.json cannot be read: ${e.message}`);
    return;
  }
  const type = project.meta && project.meta.type;
  if (type !== 'plc-project') errors.push(`project.json: type is "${type}", only plc-project can run on a board`);
  const data = project.data || {};
  const res = data.configuration && data.configuration.resource;
  if (!res || !Array.isArray(res.tasks) || !Array.isArray(res.instances)) {
    errors.push('project.json: no tasks and instances found; other version of the OpenPLC Editor?');
    return;
  }

  // ---- program parts ----
  if ((data.pous || []).length || (data.dataTypes || []).length)
    errors.push('project.json still holds POUs or data types (old format): open and save the project in the OpenPLC Editor');
  if ((data.globalVariableLists || []).length)
    errors.push(`global variable lists are not supported: ${data.globalVariableLists.map((l) => l.name).join(', ')}; use the global variables of the resource`);
  const programs = new Map();            // NAME -> file
  let ladder = false;
  for (const f of walk('pous')) {
    const isLd = /\.ld$/i.test(f);
    // A refused file: no second message that the program in it does not exist.
    if (!/\.st$/i.test(f)) programs.set(path.basename(f, path.extname(f)).toUpperCase(), f);
    if (isLd && !ladderOk) { errors.push(`${f}: ladder only works with Compile and Upload in the OpenPLC Editor itself`); continue; }
    if (!isLd && !/\.st$/i.test(f)) { errors.push(`${f}: only ST and ladder are supported`); continue; }
    // Ladder: declarations as in ST, then the rungs as JSON.
    const text = isLd ? read(f).split(/^\{/m)[0] : read(f);
    for (const [, n] of code(text).matchAll(/^\s*PROGRAM\s+([A-Za-z_]\w*)/gim)) programs.set(n.toUpperCase(), f);
    if (/\bRETAIN\b/i.test(code(text))) notes.push(`${f}: RETAIN has no effect, the firmware does not keep values`);
    if (isLd) ladder = true; else write(f, text);
  }
  for (const f of walk('datatypes')) {
    if (!/\.dt$/i.test(f)) { errors.push(`${f}: unknown file, expected .dt`); continue; }
    write(`${f}.st`, read(f));
  }

  // ---- things outside the program ----
  // pico_ecat: only there to make the addresses known to the editor (tools/openplc_arduino.sh add-io).
  const remote = walk('devices/remote').filter((f) => f !== 'devices/remote/pico_ecat.json');
  if (remote.length || (data.remoteDevices || []).length)
    errors.push(`remote devices of the editor (${remote.join(', ') || 'in project.json'}) are not supported: the firmware finds the EtherCAT modules itself`);
  if (walk('devices/servers').some((f) => f !== 'devices/servers/pico_ecat_io.json') || (data.servers || []).length)
    notes.push('servers (Modbus, S7, OPC UA, ...) are not in the firmware: left out');
  if (walk('hmi').some((f) => /\.st$/i.test(f))) notes.push('HMI screens are not in the firmware: left out');
  const known = new Set(libDirs.flatMap((d) => (fs.existsSync(d) ? fs.readdirSync(d) : []))
    .filter((f) => /\.stlib$/i.test(f)).map((f) => f.slice(0, -6).toLowerCase()));
  for (const l of data.libraries || [])
    if (!known.has(String(l.name).toLowerCase())) errors.push(`library ${l.name} is not available here`);

  // ---- global variables ----
  const blocks = { '': [], ' CONSTANT': [] };
  for (const v of res.globalVariables || []) {
    const at = (v.location || '').trim(), type = v.type && v.type.value;
    if (!IDENT.test(v.name || '') || !type) { errors.push(`global variable "${v.name}": no valid name or type`); continue; }
    if (at && !at.startsWith('%')) { errors.push(`global variable ${v.name}: location "${at}" is an alias of the editor; fill in an address (%IX0.0)`); continue; }
    if (v.flag === 'retain') notes.push(`global variable ${v.name}: RETAIN has no effect, the firmware does not keep values`);
    const init = v.initialValue === null || v.initialValue === undefined ? '' : String(v.initialValue).trim();
    blocks[v.flag === 'constant' ? ' CONSTANT' : ''].push(
      `    ${v.name}${at ? ` AT ${at}` : ''} : ${type}${init ? ` := ${init}` : ''};`);
  }

  // ---- tasks and instances ----
  const tasks = new Map();
  for (const t of res.tasks) {
    const ms = timeMs(t.interval);
    if (!IDENT.test(t.name || '')) errors.push(`task "${t.name}": no valid name`);
    else if (t.triggering !== 'Cyclic') errors.push(`task ${t.name}: ${t.triggering} is not supported, only Cyclic`);
    else if (ms === null || ms < MIN_TASK_MS) errors.push(`task ${t.name}: interval "${t.interval}" is not a time of at least ${MIN_TASK_MS} ms, such as T#10ms`);
    if (!Number.isInteger(t.priority) || t.priority < 0) errors.push(`task ${t.name}: priority "${t.priority}" is not valid`);
    tasks.set(String(t.name).toUpperCase(), t);
  }
  const used = new Set(), started = new Set(), lines = [];
  for (const i of res.instances) {
    const task = tasks.get(String(i.task || '').toUpperCase()), prog = String(i.program || '').trim();
    if (!IDENT.test(i.name || '')) errors.push(`instance "${i.name}": no valid name`);
    if (!task) errors.push(`instance ${i.name}: task "${i.task}" does not exist`);
    if (!programs.has(prog.toUpperCase())) errors.push(`instance ${i.name}: program "${prog}" does not exist`);
    if (!task) continue;
    used.add(task);
    started.add(prog.toUpperCase());
    lines.push(`    PROGRAM ${i.name} WITH ${task.name} : ${prog};`);
  }
  if (!res.instances.length) errors.push('no program instance: nothing would run (Resource in the editor)');
  for (const [n, f] of programs) if (!started.has(n)) notes.push(`${f}: no instance of this program, it does not run`);
  for (const t of tasks.values()) if (!used.has(t)) notes.push(`task ${t.name}: no program, left out`);

  // The firmware runs the tasks in the order of declaration and does not look at PRIORITY:
  // lowest number (= highest priority) first.
  const order = [...used].sort((a, b) => a.priority - b.priority);
  if (ladder) {
    // The C++ of the editor has the tasks in the order of project.json.
    const declared = [...tasks.values()].filter((t) => used.has(t));
    if (declared.some((t, i) => i && t.priority < declared[i - 1].priority))
      errors.push('with ladder the tasks must be in order of priority in the Resource, lowest number first');
    write('editor_cpp', '');
  }
  const st = ['(* made by tools/openplc_flash.sh from project.json *)', 'CONFIGURATION OPENPLC_CONFIG'];
  for (const [q, vars] of Object.entries(blocks)) if (vars.length) st.push(`  VAR_GLOBAL${q}`, ...vars, '  END_VAR');
  st.push('  RESOURCE RES0 ON PLC');
  for (const t of order) {
    st.push(`    TASK ${t.name}(INTERVAL := ${t.interval.trim()}, PRIORITY := ${t.priority});`);
  }
  st.push(...lines, '  END_RESOURCE', 'END_CONFIGURATION', '');
  write('openplc_config.st', st.join('\n'));
  if (fs.existsSync(path.join(projDir, 'plc_board.txt'))) write('plc_board.txt', read('plc_board.txt'));
  if (!errors.length) console.log(st.slice(1, -1).join('\n'));
}

main();
for (const n of notes) console.log(`NOTE  ${n}`);
for (const e of errors) console.log(`ERROR ${e}`);
process.exit(errors.length ? 1 : 0);
