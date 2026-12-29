# Pico ECAT PLC (VS Code extension)

Icon in the VS Code activity bar with buttons for the ST projects:

| button | does |
|---|---|
| New project  | asks for the location (`projects/` or another folder), a name and the board, creates the project (`tools/st_new.sh`) and opens it |
| Open project | list of everything in `projects/` and recent projects outside it, or another folder |
| Board: ...   | shows the board of this project; click to choose W55RP20 (EtherCAT + GPIO), RP2040 (Raspberry Pi Pico, GPIO only), Pico 2 W (GPIO only), Pico 2 W + W5500 or W6300-EVB-Pico2 (both EtherCAT + GPIO) |
| Build        | compile ST to C++ and build the firmware (`tools/st_flash.sh -n`) |
| Flash        | the same, then flash (`tools/st_flash.sh`) |

The board is kept in `plc_board.txt` in the project folder; without that file
it is the W55RP20. `tools/st_flash.sh` reads it, so the Flash and Build buttons in
the status bar use the same board.

Board, Build and Flash only appear when a folder with `.st` files is open. All
`.st` files in that folder belong to one project. The folder of the whole repo
does not count as a project.

## Installing or updating

In PowerShell, from the root folder of the repo:

```powershell
powershell -ExecutionPolicy Bypass -File tools\vscode-extension\pack.ps1 -Install
```

Then in VS Code: Ctrl+Shift+P > `Developer: Reload Window`. Without `-Install`
the script only creates the `.vsix` (Extensions > ... > Install from VSIX).
After a change, increase `version` in `package.json`.

## Library

When an `.st` file is opened, the extension adds `lib/stlib` of the repo to
`strucpp.libraryPaths` in the user settings. The ST editor then knows the blocks of
`lib/st/` (`ETC_AxisDS402`, `ETC_CO_SdoWrite`, ...). After a change in `lib/st/`: build, then
Ctrl+Shift+P > `STruC++: Refresh Libraries`.

## Settings

- `picoEcatPlc.repoPath`: folder of the repo. Filled in automatically on first
  use; if no folder of the repo is open, the extension asks for it.
  Change it if you move the repo.
- `picoEcatPlc.bashPath`: `bash.exe` of Git for Windows.
