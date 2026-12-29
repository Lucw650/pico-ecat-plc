// Pico ECAT PLC / RP2040 / Pico 2 W: activity bar buttons around tools/st_new.sh and tools/st_flash.sh.
// The scripts do the work; this extension only starts them.
const vscode = require('vscode');
const fs = require('fs');
const path = require('path');
const { execFile } = require('child_process');

const PROJECTS = 'projects';
const NAME_RE = /^[A-Za-z][A-Za-z0-9_-]*$/;     // same rule as tools/st_new.sh

// Board of a project: in this file in the project folder, read by tools/st_flash.sh.
// No file: the first board. The ids are those of st_flash.sh -b.
const BOARD_FILE = 'plc_board.txt';
const BOARDS = [
  { id: 'w55rp20', label: 'W55RP20', description: 'EtherCAT + local GPIO' },
  { id: 'rp2040', label: 'RP2040', description: 'Raspberry Pi Pico, local GPIO only' },
  { id: 'pico2w', label: 'Pico 2 W', description: 'Raspberry Pi Pico 2 W (RP2350), local GPIO only' },
  { id: 'pico2w_w5500', label: 'Pico 2 W + W5500', description: 'Pico 2 W with an external W5500, EtherCAT + local GPIO' },
  { id: 'w6300_pico2', label: 'W6300-EVB-Pico2', description: 'WIZnet board (RP2350 + W6300), EtherCAT + local GPIO' },
];

const config = () => vscode.workspace.getConfiguration('picoEcatPlc');
const isRepo = (dir) => ['st_new.sh', 'st_flash.sh'].every((f) => fs.existsSync(path.join(dir, 'tools', f)));

// The repo that contains dir: dir itself or a parent. undefined if there is none.
function repoAbove(dir) {
  for (; ; dir = path.dirname(dir)) {
    if (isRepo(dir)) return dir;
    if (dir === path.dirname(dir)) return undefined;
  }
}

// Repo: the setting, otherwise a parent of an open folder. undefined if not found.
function findRepo() {
  const set = config().get('repoPath');
  const dirs = (vscode.workspace.workspaceFolders || []).map((f) => f.uri.fsPath);
  if (set) dirs.unshift(path.resolve(set));
  for (const dir of dirs) {
    const repo = repoAbove(dir);
    if (repo) return repo;
  }
  return undefined;
}

// Same, but asks for the folder when it is not found. Remembers it, so the
// buttons also work in a window without a project.
async function getRepo() {
  let repo = findRepo();
  if (!repo) {
    const dir = await pickFolder('One time only: choose the pico-ecat-plc folder (containing tools and projects)', 'Use this folder');
    if (!dir) return undefined;
    repo = repoAbove(dir);             // a subfolder is fine too
    if (!repo) throw new Error(`tools/st_new.sh and tools/st_flash.sh not found in ${dir} or a folder above it`);
  }
  if (config().get('repoPath') !== repo) {
    await config().update('repoPath', repo, vscode.ConfigurationTarget.Global);
  }
  return repo;
}

function getBash() {
  const bash = config().get('bashPath');
  if (!fs.existsSync(bash)) throw new Error(`Git Bash not found: ${bash} (setting picoEcatPlc.bashPath)`);
  return bash;
}

// Is p the base folder or something in it?
const isInside = (base, p) => {
  const rel = path.relative(base, p);
  return rel !== '..' && !rel.startsWith('..' + path.sep) && !path.isAbsolute(rel);
};

// Project folder inside the repo (projects/<name>/) that contains the given path.
function projectOf(repo, file) {
  const parts = path.relative(repo, file).split(path.sep);
  if (parts[0].toLowerCase() === PROJECTS && parts[1]) return path.join(repo, PROJECTS, parts[1]);
  return undefined;
}

// Does the folder contain ST files? Cached: this runs at every editor change.
const stFiles = new Map();
function hasStFiles(dir) {
  if (!stFiles.has(dir)) {
    stFiles.set(dir, Promise.resolve(vscode.workspace.findFiles(
      new vscode.RelativePattern(vscode.Uri.file(dir), '**/*.{st,ST,iecst}'),
      '**/{generated,build,node_modules}/**', 1)).then((r) => r.length > 0));
  }
  return stFiles.get(dir);
}

// Project of this window: a project of the repo, or any open folder with ST files.
async function currentProject(repo) {
  const folders = (vscode.workspace.workspaceFolders || []).map((f) => f.uri.fsPath);
  const doc = vscode.window.activeTextEditor && vscode.window.activeTextEditor.document;
  const file = doc && doc.uri.scheme === 'file' ? [doc.uri.fsPath] : [];
  if (repo) {
    for (const p of [...folders, ...file]) {
      const proj = projectOf(repo, p);
      if (proj && fs.existsSync(proj) && fs.statSync(proj).isDirectory()) return proj;
    }
  }
  for (const dir of folders) {
    // The repo itself (or a folder above it) holds several projects: not 1 project.
    if (repo ? isInside(dir, repo) : isRepo(dir)) continue;
    if (await hasStFiles(dir)) return dir;
  }
  return undefined;
}

// Tell the ST editor (STruC++) where the library with ETC_AxisDS402 etc. is. In the user
// settings: they also apply to projects outside the repo. A folder that is gone is removed.
async function setLibraryPath() {
  const repo = findRepo();
  const dir = repo && path.join(repo, 'lib', 'stlib');
  if (!dir || !fs.existsSync(dir)) return;
  const conf = vscode.workspace.getConfiguration('strucpp');
  const info = conf.inspect('libraryPaths');
  if (!info) return;                                  // STruC++ is not installed
  const old = info.globalValue || [];
  const same = (a, b) => path.resolve(a).toLowerCase() === path.resolve(b).toLowerCase();
  if (old.some((d) => same(d, dir))) return;
  const keep = old.filter((d) => !/[\\/]lib[\\/]stlib[\\/]?$/i.test(d) || fs.existsSync(d));
  await conf.update('libraryPaths', [...keep, dir], vscode.ConfigurationTarget.Global);
}

async function updateContext() {
  const project = await currentProject(findRepo());
  vscode.commands.executeCommand('setContext', 'picoEcatPlc.hasProject', !!project);
  // Selects the Board button with the right text (viewsWelcome in package.json).
  vscode.commands.executeCommand('setContext', 'picoEcatPlc.board', project ? readBoard(project) : '');
}

// Board id of a project; an unknown text is returned as it is (st_flash.sh refuses it).
function readBoard(project) {
  const file = path.join(project, BOARD_FILE);
  if (!fs.existsSync(file)) return BOARDS[0].id;
  return fs.readFileSync(file, 'utf8').trim().toLowerCase();
}

const writeBoard = (project, id) => fs.writeFileSync(path.join(project, BOARD_FILE), `${id}\n`);

function pickBoard(title, current) {
  return vscode.window.showQuickPick(
    BOARDS.map((b) => ({ ...b, detail: b.id === current ? '$(check) current choice' : undefined })), { title });
}

async function selectBoard() {
  const repo = await getRepo();
  if (!repo) return;
  const project = await currentProject(repo);
  if (!project) throw new Error('First open the folder of an ST project (with .st files).');
  const pick = await pickBoard(`Board of ${path.basename(project)}`, readBoard(project));
  if (!pick) return;
  writeBoard(project, pick.id);
  await updateContext();
}

// Projects outside the repo that were created, opened or built before.
let state;
const RECENT = 'recentProjects';
const recent = () => state.get(RECENT, []).filter((d) => fs.existsSync(d));
async function remember(repo, dir) {
  if (projectOf(repo, dir)) return;            // always listed already
  await state.update(RECENT, [dir, ...recent().filter((d) => d.toLowerCase() !== dir.toLowerCase())].slice(0, 15));
}

async function pickFolder(title, openLabel) {
  const pick = await vscode.window.showOpenDialog({
    canSelectFolders: true, canSelectFiles: false, title, openLabel,
  });
  return pick && pick[0].fsPath;
}

function openFolder(dir) {
  // Keep a window that already has a folder; reuse an empty one.
  const forceNewWindow = !!(vscode.workspace.workspaceFolders || []).length;
  return vscode.commands.executeCommand('vscode.openFolder', vscode.Uri.file(dir), { forceNewWindow });
}

// Runs tools/st_new.sh and returns the new project folder.
function createProject(repo, name, parent = path.join(repo, PROJECTS)) {
  return new Promise((resolve, reject) => {
    const script = path.join(repo, 'tools', 'st_new.sh').replace(/\\/g, '/');
    const where = parent === path.join(repo, PROJECTS) ? [] : ['-d', parent];
    execFile(getBash(), [script, '-n', ...where, name], { cwd: repo, windowsHide: true }, (err, _out, stderr) => {
      if (err) reject(new Error(stderr.trim() || err.message));
      else resolve(path.join(parent, name));
    });
  });
}

async function newProject() {
  const repo = await getRepo();
  if (!repo) return;
  const own = path.join(repo, PROJECTS);
  // Folders used before (parents of recent projects) are offered again.
  const parents = [...new Set(recent().map((d) => path.dirname(d)))].filter((d) => d !== own);
  const where = await vscode.window.showQuickPick([
    { label: PROJECTS, description: own, dir: own },
    ...parents.map((dir) => ({ label: path.basename(dir) || dir, description: dir, dir })),
    { label: '$(folder) Other folder...', alwaysShow: true },
  ], { title: 'New ST project: where?' });
  if (!where) return;
  const parent = where.dir || await pickFolder('Folder to create the new project in', 'Create here');
  if (!parent) return;
  const name = await vscode.window.showInputBox({
    title: 'New ST project',
    prompt: `Name of the new folder in ${parent}`,
    validateInput: (v) => {
      if (!NAME_RE.test(v)) return 'Start with a letter; then only letters, digits, _ and -';
      if (fs.existsSync(path.join(parent, v))) return 'This folder already exists';
      return undefined;
    },
  });
  if (!name) return;
  const board = await pickBoard(`Board of ${name}`);
  if (!board) return;
  const dir = await createProject(repo, name, parent);
  writeBoard(dir, board.id);
  await remember(repo, dir);
  await openFolder(dir);
}

function listProjects(repo) {
  const root = path.join(repo, PROJECTS);
  const own = fs.existsSync(root)
    ? fs.readdirSync(root, { withFileTypes: true }).filter((e) => e.isDirectory()).map((e) => path.join(root, e.name))
    : [];
  return [...own, ...recent()];
}

async function openProject() {
  const repo = await getRepo();
  if (!repo) return;
  const items = listProjects(repo).map((dir) => ({
    label: path.basename(dir), description: isInside(repo, dir) ? path.relative(repo, dir) : dir, dir,
  }));
  items.push({ label: '$(folder) Other folder...', alwaysShow: true });
  const pick = await vscode.window.showQuickPick(items, { title: 'Open ST project' });
  if (!pick) return;
  const dir = pick.dir || await pickFolder('Folder of the ST project', 'Open');
  if (!dir) return;
  if (!pick.dir) {
    if (isInside(dir, repo)) throw new Error(`${dir} contains the whole repo; choose the folder of 1 project.`);
    if (!await hasStFiles(dir)) throw new Error(`No .st files in ${dir}`);
  }
  await remember(repo, dir);
  await openFolder(dir);
}

async function runFlash(label, options) {
  const repo = await getRepo();
  if (!repo) return undefined;
  const project = await currentProject(repo);
  if (!project) throw new Error('First open the folder of an ST project (with .st files).');
  await remember(repo, project);
  // All projects share firmware/generated and firmware/build: never two at once.
  if (vscode.tasks.taskExecutions.some((e) => e.task.definition.type === 'picoEcatPlc')) {
    throw new Error('A Build or Flash is already running.');
  }
  await vscode.workspace.saveAll(false);
  const script = path.join(repo, 'tools', 'st_flash.sh').replace(/\\/g, '/');
  const task = new vscode.Task(
    { type: 'picoEcatPlc', action: label }, vscode.TaskScope.Workspace,
    `${label} ${path.basename(project)}`, 'Pico ECAT PLC',
    new vscode.ProcessExecution(getBash(), [script, ...options, project], { cwd: repo }),
    '$pico-ecat-plc-st');
  task.presentationOptions = { reveal: vscode.TaskRevealKind.Always, clear: true, panel: vscode.TaskPanelKind.Shared };
  return vscode.tasks.executeTask(task);
}

function activate(context) {
  state = context.globalState;
  const refresh = () => { stFiles.clear(); return updateContext(); };
  const watcher = vscode.workspace.createFileSystemWatcher('**/*.{st,ST,iecst}', false, true, false);
  const boardWatcher = vscode.workspace.createFileSystemWatcher(`**/${BOARD_FILE}`);
  const command = (id, fn) => vscode.commands.registerCommand(id, async () => {
    try {
      return await fn();
    } catch (e) {
      vscode.window.showErrorMessage(`Pico ECAT PLC: ${e.message}`);
      return undefined;
    }
  });
  context.subscriptions.push(
    // Empty tree: VS Code then shows the buttons of viewsWelcome (package.json).
    vscode.window.registerTreeDataProvider('picoEcatPlc.actions', { getChildren: () => [], getTreeItem: (x) => x }),
    command('picoEcatPlc.newProject', newProject),
    command('picoEcatPlc.openProject', openProject),
    command('picoEcatPlc.selectBoard', selectBoard),
    command('picoEcatPlc.build', () => runFlash('Build', ['-n'])),
    command('picoEcatPlc.flash', () => runFlash('Flash', [])),
    watcher, watcher.onDidCreate(refresh), watcher.onDidDelete(refresh),
    boardWatcher, boardWatcher.onDidCreate(updateContext), boardWatcher.onDidChange(updateContext),
    boardWatcher.onDidDelete(updateContext),
    vscode.workspace.onDidChangeWorkspaceFolders(refresh),
    vscode.workspace.onDidChangeConfiguration(updateContext),
    vscode.window.onDidChangeActiveTextEditor(updateContext),
  );
  updateContext();
  setLibraryPath().catch((e) => console.error('Pico ECAT PLC: library path:', e));
  return { createProject, listProjects, findRepo, currentProject, readBoard };   // for tests
}

module.exports = { activate };
