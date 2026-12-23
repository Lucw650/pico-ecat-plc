# install_extensions.ps1 - install the VS Code extensions this project needs.
#   powershell -ExecutionPolicy Bypass -File tools\install_extensions.ps1 [-Check]
#   -Check   only show what is missing, install nothing
#
# Extensions that are already there are left alone, so it can be run again at
# any time. Our own extension (tools/vscode-extension) is packed and installed
# when its version differs. Afterwards: Developer: Reload Window in VS Code.
param([switch]$Check)
$ErrorActionPreference = 'Stop'

# version '' = any version is fine, the newest is installed.
$extensions = @(
    # Fixed version: the C++ it generates must match the headers in strucpp/include.
    # Newer version: also replace those headers, then change it here.
    @{ id = 'autonomylogic.strucpp-vscode';       version = '1.0.0'; why = 'ST editor and compiler' }
    # Brings cortex-debug, pico-w-go and python along by itself.
    @{ id = 'raspberry-pi.raspberry-pi-pico';     version = '';      why = 'pico-sdk and toolchain' }
    @{ id = 'ms-vscode.cpptools';                 version = '';      why = 'C/C++' }
    @{ id = 'ms-vscode.vscode-serial-monitor';    version = '';      why = 'PLC console over USB' }
    @{ id = 'spencerwmiles.vscode-task-buttons';  version = '';      why = 'Flash/Build in the status bar' }
)

$code = Join-Path $env:LOCALAPPDATA 'Programs\Microsoft VS Code\bin\code.cmd'
if (-not (Test-Path $code)) {
    $cmd = Get-Command code.cmd -ErrorAction SilentlyContinue
    if (-not $cmd) { throw 'VS Code not found: install it from https://code.visualstudio.com' }
    $code = $cmd.Source
}
if (-not (Test-Path 'C:\Program Files\Git\bin\bash.exe')) {
    Write-Warning 'Git for Windows not found: Build and Flash need its bash.exe (https://git-scm.com)'
}

function Get-Installed {
    $list = @{}
    foreach ($line in (& $code --list-extensions --show-versions)) {
        if ($line -match '^([^@\s]+)@(\S+)$') { $list[$Matches[1].ToLower()] = $Matches[2] }
    }
    if ($LASTEXITCODE -ne 0) { throw 'cannot read the installed extensions' }
    $list
}

$pack = Join-Path $PSScriptRoot 'vscode-extension\pack.ps1'
$own = Get-Content (Join-Path $PSScriptRoot 'vscode-extension\package.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$extensions += @{ id = "$($own.publisher).$($own.name)"; version = $own.version; why = 'our own buttons'; local = $true }

$have = Get-Installed
$todo = 0
$failed = @()
foreach ($e in $extensions) {
    $now = $have[$e.id.ToLower()]
    if ($now -and (-not $e.version -or $now -eq $e.version)) {
        Write-Output ('ok       {0} {1}' -f $e.id, $now)
        continue
    }
    $todo++
    $target = if ($e.version) { $e.version } else { 'newest' }
    $from = if ($now) { $now } else { 'missing' }
    Write-Output ('install  {0}: {1} -> {2} ({3})' -f $e.id, $from, $target, $e.why)
    if ($Check) { continue }
    if ($e.local) {
        try { & $pack -Install } catch { $failed += $e.id; Write-Warning "$($e.id): $_" }
    } else {
        $spec = if ($e.version) { "$($e.id)@$($e.version)" } else { $e.id }
        & $code --install-extension $spec --force
        if ($LASTEXITCODE -ne 0) { $failed += $e.id }
    }
}

Write-Output ''
if ($failed) { Write-Output "FAILED: $($failed -join ', ')"; exit 1 }
if ($todo -eq 0) { Write-Output 'Everything is installed.' }
elseif ($Check)  { Write-Output "$todo to install; run without -Check to do so." }
else             { Write-Output "DONE: $todo installed. In VS Code: Ctrl+Shift+P > Developer: Reload Window." }
