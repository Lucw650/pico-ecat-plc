# projects/ — PLC programs in Structured Text

One folder per project. The test project `test/`:

```
main.st              main file: programs main and heartbeat, CONFIGURATION
fb/blinker.st        FUNCTION_BLOCK Blinker (2 instances in main)
fb/scale.st          FUNCTION ScaleInt
```

The C++ from STruC++ goes to `firmware/generated/` (do not edit by hand).

## Multiple files

All `.st` files in a project folder and its subfolders belong
to one program and are compiled together. You simply call a function block or
function from another file; no import is needed.

- At most one file contains the `CONFIGURATION` (with `RESOURCE`, `TASK` and
  `PROGRAM ... WITH ...`): that is the main file, here `main.st`.
- No `CONFIGURATION`: the script creates one itself, with all `PROGRAM`s on
  one task of 10 ms (`DEFAULT_TASK_MS` in `tools/st_flash.sh`), in the
  order of the file names.
- Every name (program, function block, function) may occur only once
  across all files.
- A `.st` file that you do not want to build: put it outside the project folder or
  change its extension (e.g. `.st.off`).
- Preferably use addresses (`AT %IX...`) only in the programs; pass them as inputs
  and outputs to the function blocks, so that those stay reusable.

## Clock byte %IB93

Every tick the firmware fills `%IB93` with 8 clock bits, each 50 % on and 50 % off.
The clock follows the IEC time (like TON/TOF), so it stands still in STOP.

Every bit has its own global variable, with the names of TIA Portal (`_` instead of the
decimal point). The whole byte is `CLOCK : BYTE`.

| bit | global variable | Hz | period (s) |
|-----|-----------------|----|------------|
| .0 | `Clock_10Hz` | 10 | 0.1 |
| .1 | `Clock_5Hz` | 5 | 0.2 |
| .2 | `Clock_2_5Hz` | 2.5 | 0.4 |
| .3 | `Clock_2Hz` | 2 | 0.5 |
| .4 | `Clock_1_25Hz` | 1.25 | 0.8 |
| .5 | `Clock_1Hz` | 1 | 1.0 |
| .6 | `Clock_0_625Hz` | 0.625 | 1.6 |
| .7 | `Clock_0_5Hz` | 0.5 | 2.0 |

A new project declares them all in `VAR_GLOBAL`. In other projects that is not needed: what
is missing, `tools/st_flash.sh` (also the Flash and Build buttons) adds while compiling:
`CLOCK` always, a bit when a `VAR_EXTERNAL` asks for it.
The `.st` files themselves do not change. `VAR_EXTERNAL` is still needed wherever
you use them.

The bits change on the tick: with a tick of 10 ms all periods are exact.

```
CONFIGURATION CONFIG0
  VAR_GLOBAL
    Clock_1Hz AT %IX93.5 : BOOL;   (* may be omitted: added automatically *)
  END_VAR
  ...

PROGRAM main                    (* or a FUNCTION_BLOCK *)
  VAR_EXTERNAL
    Clock_1Hz : BOOL;
  END_VAR
  lamp := Clock_1Hz;            (* the same as CLOCK.5 *)
```

Single bits also work without a global variable: `clk AT %IX93.5 : BOOL;`.
`%IB` and `%QB` also work for the bus: `%IB0` reads 8 digital inputs
at once, `%QB0` writes 8 outputs. If two variables write the same
output (e.g. `%QB0` and `%QX0.3`), the one declared last wins and the firmware
reports a warning at startup.

## Board: W55RP20, RP2040, Pico 2 W or W6300-EVB-Pico2

Every project has a board: click **Board** under the Pico ECAT PLC icon in VS Code.
The choice is kept in `plc_board.txt` in the project folder (`w55rp20`,
`rp2040`, `pico2w`, `pico2w_w5500` or `w6300_pico2`); without that file it is the W55RP20.

| board | I/O |
|---|---|
| W55RP20 | EtherCAT and local GPIO |
| RP2040 (Raspberry Pi Pico) | local GPIO only |
| Pico 2 W (Raspberry Pi Pico 2 W, RP2350) | local GPIO only, no Wi-Fi |
| Pico 2 W + W5500 | EtherCAT through an external W5500, and local GPIO; no LED, no Wi-Fi |
| W6300-EVB-Pico2 (WIZnet, RP2350 + W6300) | EtherCAT and local GPIO, with LED |

On the RP2040 and the Pico 2 W without W5500 a program with EtherCAT addresses (`%IX0.0`, `%QW0`, ...) stays in STOP
with a message for each address. The clock byte `%IB93` works; `%IX90.0` is always 0.

The board connected over USB is not checked: flash the W55RP20 with the W55RP20 firmware.

## CiA 402 drives (%IW300, %QW300, %ID300)

On the boards with EtherCAT a CiA 402 servo drive on the bus is available as I/O; drive
`d` (0 to 3, in cable order) starts at `300 + 10 * d`. The addresses are in
`firmware/drive.h`. The state machine and the motion are in the ST program, with
the blocks of the library plcopen-softmotion that comes with STruC++ (`MC_Power`,
`MC_MoveAbsolute`, ...); nothing has to be imported.

| project | shows |
|---|---|
| `cia402_fb/`   | `MC_MoveAbsolute`, `MC_MoveVelocity`, `MC_Halt`, `MC_Home`, `MC_ReadStatus` |

Tested on a STEPPERONLINE AS715N (29-12-2026). The header of
`cia402_fb/main.st` lists what to look out for with these blocks.

- A program that uses these addresses controls the drives directly, without the guard of
  `ETC_AxisDS402` (`MC_AB/`). Use one of the two in a program, see
  `docs/how_it_works.txt`, 13.
- With a drive the bus runs with DC on 4 ms (`ECAT_DRIVE_CYCLE_NS`).
- At every start the firmware sets the gear 0x6091 to 131072:2000 (`PLC_DRIVE_GEAR_*` in
  `plc_config.h`): 100 drive units = 1 mm at 20 mm/rev, with the quick stop and windows
  that go with it. A drive that does not accept this is refused.
- `MC_Home` makes the present position 0 without motion (`PLC_DRIVE_HOME_METHOD` = 35).
  The firmware sets the home offset 0x607C of the drive to 0 for this.
- AS715N: C13.06 (sync error threshold) must be 3000 ns. At 48 ns it gave Er C1.0.
- Stop the PLC with `s` before flashing: otherwise a moving axis only stops on the loss of
  the bus (error 0x8700, see `docs/how_it_works.txt`, 13).
- PLC in STOP or core 0 silent: the drive gets a quick stop. This is no safety
  function: use the STO or emergency stop of the drive.

## Switches in the USB console (%IX94)

The keys `0` to `7` in the serial monitor switch `%IX94.0` to `%IX94.7` on and off, to
test without wired inputs. All off in STOP and when the monitor disconnects.

## Local GPIO (%IX200, %QX200, %IW200)

The address in the ST code determines what a pin does; there is nothing to set
in the firmware. Pins without a variable are left alone.

| address | pin | function |
|---|---|---|
| `%IX200.0` – `%IX200.7` | GPIO0 – 7   | digital input, always with pull-up |
| `%IX201.0` – `%IX201.7` | GPIO8 – 15  | same |
| `%IX202.0` – `%IX202.3` | GPIO16 – 19 | same |
| `%QX200.0` – `%QX202.3` | GPIO0 – 19  | digital output (same numbering) |
| `%IW200` – `%IW202`     | GPIO26 – 28 | analog input, 0 – 3300 mV |

`%IB200`..`%IB202` and `%QB200`..`%QB202` take 8 pins at once (202: GPIO16 – 19).
On the W55RP20, GPIO20 – 25 are used by the internal W5500.
On the W6300-EVB-Pico2, GPIO15 – 22 are used by the W6300: digital I/O is GPIO0 – 14
(`200.0` – `201.6`), plus the LED on `%QX203.1`.

Only on the RP2040 (Raspberry Pi Pico) and the Pico 2 W without W5500:

| address | pin | function |
|---|---|---|
| `%IX202.4` – `%IX202.6` | GPIO20 – 22 | digital input, always with pull-up |
| `%QX202.4` – `%QX202.6` | GPIO20 – 22 | digital output |
| `%QX203.1`              | LED         | LED on the board (Pico: GPIO25; Pico 2 W: through the Wi-Fi chip, not for fast signals). Not on a Pico W |

There `%IB202` and `%QB202` take GPIO16 – 22.

```
CONFIGURATION CONFIG0
  VAR_GLOBAL
    LOC_BUTTON AT %IX200.3 : BOOL;   (* GPIO3, contact to GND *)
    LOC_LAMP   AT %QX201.0 : BOOL;   (* GPIO8 *)
    LOC_POT    AT %IW200   : INT;    (* GPIO26, mV *)
  END_VAR
  ...

PROGRAM main
  VAR_EXTERNAL
    LOC_BUTTON : BOOL;
    LOC_LAMP   : BOOL;
  END_VAR
  LOC_LAMP := NOT LOC_BUTTON;        (* pull-up: contact closed = FALSE *)
```

- **3.3 V only**: the pins do not withstand 5 V or 24 V.
- Because of the pull-up an open input reads TRUE.
- The same pin as input and output: the PLC stays in STOP and does not configure
  any pin.
- Outputs are 0 in STOP, on a program fault and when the scan hangs.

### Pico 2 W with an external W5500

Not yet tested on hardware. Wiring:

| W5500 | Pico 2 W |
|---|---|
| MISO | GPIO16 |
| CS (SCSn) | GPIO17 |
| SCK | GPIO18 |
| MOSI | GPIO19 |
| RST | GPIO20 |
| INT | not connected |
| 3.3 V / GND | 3V3 / GND |

Free for the program: GPIO0 – 15 (`%IX200.0` – `%IX201.7`), GPIO21 and 22 (`%IX202.5`,
`%IX202.6`), the same as `%QX`, and `%IW200` – `%IW202`. The LED (`%QX203.1`) does
not exist here. Keep the wires short: the SPI runs at 12.5 MHz. The firmware tests the
SPI at startup and reports bad bytes. The pins are in `firmware/CMakeLists.txt`.

## Starting without EtherCAT

- Program without bus addresses: starts right away.
- Program with bus addresses: waits at most 5 s for the bus and then starts anyway.
  Bus inputs are then 0 (FALSE), including those of normally closed contacts; `%IX90.0` = 1
  as soon as the bus is good.
- If the bus comes up later, it is used right away. If a bus address then does
  not match, the PLC goes to STOP with a message.

Settings in `firmware/plc_config.h`: `PLC_START_WITHOUT_BUS`, `PLC_BUS_WAIT_MS`.

## test/main.st

| input   | function                        | output  |
|---------|---------------------------------|---------|
| %IX0.0  | pass through                    | %QX1.0  |
| %IX0.1  | switch-on delay TON 1 s         | %QX1.1  |
| %IX0.2  | count pulse (CTU, PV 5)         | %QX1.2 (counter >= 5), %QW1 (value) |
| %IX0.3  | reset counter                   |         |
| —       | blinker 1: Blinker, 500 ms      | %QX3.0  |
| —       | blinker 2: Blinker, 1 s         | %QX2.0  |
| %IW0    | analog: ScaleInt(IW0, 2, 5000)  | %QW0    |
| %IW0    | threshold IW0 > 5000            | %QX1.7  |
| —       | clock byte .5 / .3 / .7 (1 / 2 / 0.5 Hz) | %QX3.1 / %QX3.2 / %QX3.3 |
| —       | whole clock byte                | %QB0 (%QX0.0..%QX0.7) |
| —       | clock bit .0 (10 Hz) on GPIO19  | %QX202.3 |
| —       | heartbeat, task 10 ms: toggles every 16 runs (about 3 Hz) | %QX1.6 |

Tasks: `FAST` 10 ms (main), `SLOW` 10 ms (heartbeat).

## Examples for EtherCAT: SDO/ and MC_AB/

| project | what | blocks from `lib/st/` |
|---------|------|------------|
| `SDO/`  | a button (GPIO3) writes one CoE object with `ETC_CO_SdoWrite` | `etc_co_sdo.st` |
| `cia402_test/` | CiA402 drive through `ETC_AxisDS402`: shuttle between `POS_A` and `POS_B`. **The motor starts by itself**, no inputs needed; the position at the start becomes 0; `s` = stop, `x` = start again. The drive needs Alias ID 1 (AS715N: C13.01). Writes the settings of the drive itself (SDO). Tested on an AS715N | `etc_axis.st`, `etc_co_sdo.st` |
| `MC_AB/` | CiA402 drive with the `MC_` blocks: home, then A to B and back. **The axis moves**: read `docs/how_it_works.txt`, 13 first | `etc_axis.st` |

These blocks are in the library `pico-ecat`: use them in any project, nothing to copy or
import. The source is in `lib/st/`; Build and Flash make `lib/stlib/pico-ecat.stlib` from it
when it has changed (never edit that file by hand). An own block for all projects: put its
`.st` file in `lib/st/`.

- A project that still has its own copy of `etc_axis.st` or `etc_co_sdo.st`: delete the copy.
- The ST editor knows the blocks through the extension Pico ECAT PLC 0.9.0 or newer
  (`tools/vscode-extension/README.md`). After a change in `lib/st/`: Build, then
  Ctrl+Shift+P > `STruC++: Refresh Libraries`.

The `MC_` blocks themselves (`MC_Power`, `MC_MoveAbsolute`, ...) come with STruC++;
nothing to copy.

## In VS Code: Flash and Build buttons

Click the Pico ECAT PLC icon in the activity bar (extension, see
`tools/vscode-extension/README.md`) and open the project with **Open project**:

- **Flash**: compile all `.st` files, build the firmware and flash.
- **Build**: the same without flashing.

It does not matter which file is open. VS Code saves everything first.
Errors in the ST code are underlined in red in the right file and listed in the
Problems panel. Requires: Git for Windows.

Projects created with `tools/st_new.sh` or **New project** have the same
buttons in the status bar too, through `.vscode/` and the "Task Buttons" extension
(spencerwmiles.vscode-task-buttons). Ctrl+Shift+B also builds there.

## After a change: everything in one go (Git Bash)

```sh
tools/st_flash.sh projects/test       # ST -> C++ -> firmware -> flash
tools/st_flash.sh -n projects/test    # do not flash
tools/st_flash.sh -b rp2040 projects/test1   # other board than in plc_board.txt
tools/st_flash.sh other/folder        # project outside projects/
```

Without a folder the script takes the only project in `projects/`; if there are more,
it shows the list and stops.

On an error in the ST code the script stops and
`firmware/generated/` stays unchanged. Flashing uses picotool over USB (no BOOTSEL button needed);
if that fails, the script tells how to do it by hand.

## ST to C++

Compile only, without building the firmware (from the root folder):

```sh
ELECTRON_RUN_AS_NODE=1 "$LOCALAPPDATA/Programs/Microsoft VS Code/Code.exe" tools/lsp_compile.js \
  ~/.vscode/extensions/autonomylogic.strucpp-vscode-1.0.0/out/server.js projects/test/main.st firmware/generated --workspace --clock
```

## New project

In VS Code: the Pico ECAT PLC icon in the activity bar (extension, see
`tools/vscode-extension/README.md`), or Ctrl+Shift+P > `Tasks: Run Task` >
`New ST project`, and type a
name. Or in Git Bash:

```sh
tools/st_new.sh my_project         # creates projects/my_project/ and opens it
tools/st_new.sh -n my_project      # do not open in VS Code
tools/st_new.sh -d 'D:\Customers' press1   # in another, existing folder
```

The project gets a `main.st` and the Flash and Build buttons. An existing
folder is never changed. The task is in the VS Code user tasks
(`Tasks: Open User Tasks`), not in this repo.

Outside `projects/`, the project's `.vscode/tasks.json` contains the full
path to this repo: change it if you move the repo. The buttons of the
extension use the `picoEcatPlc.repoPath` setting.

All projects share `firmware/generated/` and the build folder of their board
(`firmware/build/` for the W55RP20, `firmware/build-rp2040/` for the RP2040, `firmware/build-pico2w/` for the Pico 2 W,
`firmware/build-pico2w-w5500/` for the Pico 2 W + W5500,
`firmware/build-w6300-pico2/` for the W6300-EVB-Pico2): these
always hold the last project built.

## Projects of the OpenPLC Editor

Save the project in the editor, then from Git Bash:

```bash
tools/openplc_flash.sh "C:\path\to\project"                 # W55RP20
tools/openplc_flash.sh -n "C:\path\to\project"              # only build
tools/openplc_flash.sh -b w6300_pico2 "C:\path\to\project"  # another board
```

The script takes the tasks, program instances and global variables from `project.json`, copies
the ST files and data types to a temporary folder and runs `st_flash.sh` on it. The project does
not change. The Compile and Upload buttons of the editor build a firmware without the EtherCAT
master, unless you install the experiment below.

- Only ST; ladder only with Compile in the editor itself, see below. With FBD, SFC, IL,
  Python or C++ blocks, global variable lists, remote devices, tasks that are not cyclic or
  faster than 1 ms, or an unknown library it stops with a message.
- The board chosen in the editor is not used: `-b` or a file `plc_board.txt` in the project.
- Tasks run in the order of their priority (lowest number first), but do not interrupt each other.
- Left out, with a note: servers (Modbus, ...), HMI screens and RETAIN.
- For `ETC_AxisDS402` and the SDO blocks, import `lib/stlib/pico-ecat.stlib` in the editor. In
  its simulator there is no bus: the axis stays offline.

### Experimental: Compile and Upload in the editor itself

Step by step for a new project, in Dutch: [openplc_nieuw_project.docx](../docs/openplc_nieuw_project.docx).

```bash
tools/openplc_arduino.sh install                       # once, and after an update of the rp2040 core
tools/openplc_arduino.sh add-io "C:\path\to\project"   # once per project, with the project closed
tools/openplc_arduino.sh remove                        # back to normal
```

Then choose the device **Raspberry Pico W** and the serial port of the board, save, and click
Compile or Upload. `install` adds a `boards.local.txt` to the Arduino core of the editor, which for
this one board replaces the linked program by the firmware of this repo. Upload stops the PLC first
and starts the new program at once: **an axis may start to move by itself.**

- For the W55RP20, or the RP2040 with `plc_board.txt`. A real Pico W cannot be used in the editor
  until `remove`.
- `add-io` adds a remote device `pico_ecat` and an S7 server `pico_ecat_io`, only to make the
  addresses known to the editor. They are not in the firmware. Do not change them.

  | addresses | for |
  |---|---|
  | `%IX0.0`..`7.7`, `%QX0.0`..`7.7`, `%IW0`..`15`, `%QW0`..`15` | EtherCAT modules |
  | `%IX90.0`..`94.7`, `%IW90`..`179` | bus status, clock bits, switches, faults |
  | `%IX200.0`..`203.7`, `%QX200.0`..`203.7`, `%IW200`..`202` | GPIO |
  | `%IX300.0`..`339.7`, `%IW300`..`339`, `%QW300`..`339` | drives: online, status, controlword |

- The editor has no `%ID`, `%QD`, `%IB` and `%QB` on a Pico. So a drive cannot be moved through
  `%QD300`: use `ETC_AxisDS402`. For the clock use the bits (`%IX93.5`), not `%IB93`.
- Whether an address really exists on the board, the firmware checks at the start (see the log).
- Close a serial monitor before Upload, otherwise the PLC cannot be stopped first.
- Ladder (LD) works here, for programs and function blocks, also mixed with ST. For such a project
  the firmware takes the C++ that the editor makes, with the library `pico-ecat` as imported in the
  editor. The tasks must then be in order of priority. Tested on hardware with a simple block.
- The online debugger of the editor does not work.
