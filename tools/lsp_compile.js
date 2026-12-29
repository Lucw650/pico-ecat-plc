// Calls the STruC++ language server (from the VS Code extension) to compile a .st file to C++.
// Usage: node lsp_compile.js <server.js> <file.st> <output folder> [--workspace[=folder]] [--clock]
//   --workspace: also include all other .st files in the folder of <file.st> (or in folder),
//                with subfolders (not: generated/, build/, .*),
//                e.g. function blocks in their own files. Output: 1 .cpp/.hpp
//                named after <file.st>.
//   --libs=<folder>: also use the .stlib libraries in this folder.
//   --lib=<name>@<version>: make a library instead of C++: <output folder>/<name>.stlib from all
//                .st files (with --workspace). Skipped when it already holds these sources.
//   --clock:     add the clock byte (VAR_GLOBAL CLOCK AT %IB93 : BYTE) to the CONFIGURATION in
//                <file.st>, and the clock bits (Clock_1Hz AT %IX93.5 : BOOL, ...) that a
//                VAR_EXTERNAL asks for. Not those a VAR_GLOBAL already declares. Only in memory:
//                the file does not change, and line numbers in messages stay correct.
const { spawn } = require('child_process');
const fs = require('fs');
const path = require('path');
const { pathToFileURL } = require('url');

const args = process.argv.slice(2);
const wsArg = args.find((a) => a.startsWith('--workspace'));
const workspace = !!wsArg;
const wsDir = wsArg && wsArg.includes('=') ? path.resolve(wsArg.slice(wsArg.indexOf('=') + 1)) : null;
const addClock = args.includes('--clock');
const option = (name) => (args.find((a) => a.startsWith(`--${name}=`)) || '').slice(name.length + 3);
const libs = option('libs');
const [libName, libVersion] = option('lib').split('@');
const [serverJs, stFile, outDir] = args.filter((a) => !a.startsWith('--'));

// Comments and strings -> spaces (same length, so positions stay valid).
const blank = (s) => s.replace(/\(\*[\s\S]*?\*\)|\/\*[\s\S]*?\*\/|\/\/[^\n]*|'(?:\$[\s\S]|[^'$\n])*'|"(?:\$[\s\S]|[^"$\n])*"/g,
  (m) => m.replace(/[^\n]/g, ' '));
// The bits of the clock byte, .0 to .7. Names as in TIA Portal, with _ for the decimal point.
const CLOCK_BITS = ['Clock_10Hz', 'Clock_5Hz', 'Clock_2_5Hz', 'Clock_2Hz',
  'Clock_1_25Hz', 'Clock_1Hz', 'Clock_0_625Hz', 'Clock_0_5Hz'];
// Is name declared in a block of this kind (VAR_GLOBAL or VAR_EXTERNAL)?
const declares = (s, kind, name) =>
  (blank(s).match(new RegExp(`\\b${kind}\\b[\\s\\S]*?\\bEND_VAR\\b`, 'gi')) || [])
    .some((b) => new RegExp(`\\b${name}\\b\\s*(,|:|AT\\b)`, 'i').test(b));
function withClock(s, texts) {
  const missing = (n) => !texts.some((t) => declares(t, 'VAR_GLOBAL', n));
  const add = missing('CLOCK') ? ['CLOCK AT %IB93 : BYTE;'] : [];
  CLOCK_BITS.forEach((n, bit) => {
    if (missing(n) && texts.some((t) => declares(t, 'VAR_EXTERNAL', n)))
      add.push(`${n} AT %IX93.${bit} : BOOL;`);
  });
  if (!add.length) return s;
  const m = /\bCONFIGURATION\s+[A-Za-z_]\w*/i.exec(blank(s));
  if (!m) return s;
  const at = m.index + m[0].length;
  console.log('added to the CONFIGURATION:', add.join(' '));
  return s.slice(0, at) + ` VAR_GLOBAL ${add.join(' ')} END_VAR` + s.slice(at);
}
// Does the .stlib hold exactly these sources? (it keeps a copy of them)
const lf = (s) => s.replace(/\r\n/g, '\n');
function upToDate(stlib, files) {
  try {
    const j = JSON.parse(fs.readFileSync(stlib, 'utf-8'));
    return j.manifest.version === libVersion && j.sources.length === files.length &&
      files.every((f) => j.sources.some((s) => s.fileName === path.basename(f) && lf(s.source) === lf(fs.readFileSync(f, 'utf-8'))));
  } catch { return false; }
}
if (libName) {
  const dir = wsDir || path.dirname(path.resolve(stFile));
  const files = fs.readdirSync(dir).filter((f) => /\.(st|iecst)$/i.test(f)).map((f) => path.join(dir, f));
  if (upToDate(path.join(outDir, `${libName}.stlib`), files)) {
    console.log(`library ${libName}: up to date`);
    process.exit(0);
  }
}
const srv = spawn(process.execPath, [serverJs, '--stdio'], {
  env: { ...process.env, ELECTRON_RUN_AS_NODE: '1' },
  stdio: ['pipe', 'pipe', 'inherit'],
});

let id = 0;
const pending = new Map();
function send(msg) {
  const s = JSON.stringify({ jsonrpc: '2.0', ...msg });
  srv.stdin.write(`Content-Length: ${Buffer.byteLength(s)}\r\n\r\n${s}`);
}
function request(method, params) {
  const i = ++id;
  send({ id: i, method, params });
  return new Promise((res) => pending.set(i, res));
}
let buf = Buffer.alloc(0);
srv.stdout.on('data', (d) => {
  buf = Buffer.concat([buf, d]);
  for (;;) {
    const h = buf.indexOf('\r\n\r\n');
    if (h < 0) return;
    const len = parseInt(/Content-Length: (\d+)/i.exec(buf.slice(0, h).toString())[1], 10);
    if (buf.length < h + 4 + len) return;
    const msg = JSON.parse(buf.slice(h + 4, h + 4 + len).toString());
    buf = buf.slice(h + 4 + len);
    if (msg.id !== undefined && pending.has(msg.id) && msg.method === undefined) {
      pending.get(msg.id)(msg);
      pending.delete(msg.id);
    } else if (msg.id !== undefined && msg.method) {
      // request from the server (e.g. workspace/configuration): only the library folder
      const conf = libs ? { libraryPaths: [path.resolve(libs)], autoDiscoverLibraries: false } : null;
      send({ id: msg.id, result: msg.method === 'workspace/configuration' ? (msg.params.items || []).map(() => conf) : null });
    }
  }
});

(async () => {
  const dir = path.dirname(path.resolve(stFile));
  const uri = pathToFileURL(path.resolve(stFile)).href;
  // No workspaceFolders: the server would scan the folder itself and then
  // include the main file twice (different path notation). With --workspace
  // the other .st files are passed below as open documents instead.
  await request('initialize', {
    processId: process.pid,
    rootUri: null,
    workspaceFolders: null,
    capabilities: {},
    initializationOptions: {},
  });
  send({ method: 'initialized', params: {} });
  const open = (file, text = lf(fs.readFileSync(file, 'utf-8'))) => send({ method: 'textDocument/didOpen', params: { textDocument: {
    uri: pathToFileURL(file).href, languageId: 'st', version: 1, text } } });
  const byName = {};   // file name -> full path (the server only reports the name)
  const others = [];
  if (workspace) {
    const walk = (d) => {
      for (const e of fs.readdirSync(d, { withFileTypes: true })) {
        const f = path.join(d, e.name);
        if (e.isDirectory()) { if (!/^(\.|generated$|node_modules$|build$)/.test(e.name)) walk(f); }
        else if (/\.(st|iecst)$/i.test(e.name) && path.resolve(f) !== path.resolve(stFile)) others.push(f);
      }
    };
    walk(wsDir || dir);
    for (const f of others) { byName[path.basename(f).toLowerCase()] = path.resolve(f); }
    console.log('files:', [stFile, ...others].map((f) => path.relative(wsDir || dir, path.resolve(f))).join(', '));
  }
  let mainText = fs.readFileSync(stFile, 'utf-8');
  if (addClock)
    mainText = withClock(mainText, [mainText, ...others.map((f) => fs.readFileSync(f, 'utf-8'))]);
  open(path.resolve(stFile), mainText);
  for (const f of others) open(f);
  await new Promise((r) => setTimeout(r, 1500));
  const r = libName ? await request('strucpp/compileLib', { libName, libVersion })
    : await request('strucpp/compile', { uri, workspace });
  const res = r.result || {};
  console.log('success:', res.success);
  // file:line:column: recognised by the problemMatcher in tools/st_template/tasks.json
  // d.file = name of another file from the folder (with --workspace)
  const where = (d) => !d.file ? path.resolve(stFile)
    : byName[path.basename(d.file).toLowerCase()] || path.resolve(dir, d.file);
  const loc = (d) => `${where(d)}:${d.line || 1}:${d.column || 1}:`;
  for (const e of res.errors || []) console.log('ERROR', loc(e), e.message);
  for (const w of res.warnings || []) console.log('WARNING', loc(w), w.message);
  if (res.success && libName) {
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, `${libName}.stlib`), res.archiveJson + '\n');
    console.log(`written: ${libName}.stlib`);
  } else if (res.success) {
    fs.mkdirSync(outDir, { recursive: true });
    const base = res.primaryFileName.replace(/\.(st|iecst)$/i, '');
    fs.writeFileSync(path.join(outDir, base + '.cpp'), res.cppCode);
    fs.writeFileSync(path.join(outDir, base + '.hpp'), res.headerCode);
    console.log('written:', base + '.cpp/.hpp');
  }
  srv.kill();
  process.exit(res.success ? 0 : 1);   // 1 = error in the ST code (for scripts)
})();
