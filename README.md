# pico-ecat-plc: a small PLC with EtherCAT I/O on the W55RP20

Write a PLC program in IEC 61131-3 Structured Text, press **Flash**, and it runs on a
WIZnet W55RP20 (RP2040 + W5500) as an EtherCAT master. The program uses
the usual addresses: `%IX`, `%QX`, `%IW` and `%QW`.

- EtherCAT master with digital and analog I/O modules (list below)
- GPIO pins of the board as local I/O, also without EtherCAT
- SDO writes from the program, with the interface of the CODESYS `ETC_CO_SdoWrite` blocks
- CiA402 drives with the `MC_` blocks of STruC++
- Compile, build and flash from VS Code or from Git Bash

The ST compiler is [STruC++](https://github.com/Autonomy-Logic/STruCpp) of Autonomy Logic.
This is an independent project, not part of OpenPLC.

> **Safety.** This is experimental software, not a safety controller. It has no
> certification and comes without warranty. Do not use it where a fault can hurt people
> or cause damage. Machines, and drives in particular, need their own emergency stop in
> hardware (STO).

## Status

| board | I/O | tested |
|---|---|---|
| WIZnet W55RP20 | EtherCAT + GPIO | on hardware |
| Raspberry Pi Pico 2 W | GPIO | on hardware |
| Pico 2 W + external W5500 | EtherCAT + GPIO | built only |
| WIZnet W6300-EVB-Pico2 | EtherCAT + GPIO | built only |
| Raspberry Pi Pico (RP2040) | GPIO | built only |

Drives as I/O (`%IW300`, ...): on hardware, 1 AS715N on the W55RP20. Drives through
`ETC_AxisDS402`, found by Alias ID, and SDO writes: on hardware with the same drive, normal
operation only. Faults, stops while moving and more than 1 drive: simulation only.

## Quick start

The tools are for Windows 10/11 with Git for Windows and VS Code.

```
git clone https://github.com/Lucw650/pico-ecat-plc.git
```

Then follow [Compiling and flashing](#compiling-and-flashing) and open a project:
[`projects/led`](projects/led) blinks the LED of a Pico or Pico 2 W, without EtherCAT; [`projects/test`](projects/test) is the
test program for the W55RP20. Choose the board per project with the **Board** button.
How it all works: [`docs/how_it_works.txt`](docs/how_it_works.txt).

## Folders

```
docs/how_it_works.txt        how it works, start here: cores, runtime, numbering, faults, licence
LICENSE                      MIT, for the own code (see Licence below)
lib/ethercat/                EtherCAT master: core + I/O API + W55RP20 port
  src/                       ecat_frame, ecat_master, ecat_coe, ecat_dc, ecat_alias, ecat_io,
                             ecat_cia402, ecat_axis_guard
  port/w55rp20/              HAL: PIO SPI to the internal W5500, MACRAW
  port/w6300/                HAL: PIO QSPI to the W6300, MACRAW
  tests/                     sim_hal.c/h: simulated slaves for tests on the PC;
                             sim_do16_test.c: 16-channel output terminals;
                             sim_unknown_test.c: unknown slaves on the bus;
                             sim_sdo_job_test.c: SDO write during operation;
                             sim_cia402_test.c: start-up of a drive;
                             sim_guard_test.c: guard between program and drive
  docs/                      io_api_usage.txt, io_numbering.txt
lib/stlib/pico-ecat.stlib    library made from lib/st by tools/st_flash.sh: the blocks below,
                             in every project without copying
lib/st/etc_co_sdo.st         ST blocks ETC_CO_SdoWrite, -4 and -DWord (SDO write as in CODESYS):
                             see docs/how_it_works.txt, 12
lib/st/etc_axis.st           ST block ETC_AxisDS402: CiA402 drive for the MC_ blocks of STruC++,
                             example projects/MC_AB
firmware/                    pico-sdk/VS Code project (target pico_ecat_plc)
  main.c                     startup; core 1: EtherCAT loop, image <-> modules
  main_gpio.c                the same for the boards without EtherCAT
  drive.c/h                  CiA 402 drives as I/O (%IW300, %QW300, %ID300, ...)
  io_image.c/h               shared image core 0 <-> core 1 (spinlock), log
  local_io.c/h               GPIO pins of the board as I/O (%IX200, %QX200, %IW200)
  plc_runtime.cpp            core 0: scan, tasks, locatedVars, USB console
  plc_axis.cpp/h             drives for the MC_ blocks (lib/st)
  plc_sdo.cpp/h              SDO writes from the program (lib/st)
  plc_config.h               cycle, autostart, address check, expected setup
  generated/                 C++ of the last ST project built (by st_flash.sh)
strucpp/                     STruC++ runtime headers (from the VS Code extension 1.0.0)
                             + COPYING, LICENSE (GPL-3.0), COPYING.RUNTIME (exception)
projects/                    ST projects, 1 folder per project (see projects/README.md)
  test/                      test program: main.st + fb/
tools/st_new.sh              new empty ST project in projects/<name>/ (see projects/README.md)
tools/st_template/           Flash and Build buttons for a new project
tools/install_extensions.ps1 install all required VS Code extensions (-Check: only show)
tools/vscode-extension/      VS Code extension: Pico ECAT PLC icon in the activity bar (see README there)
tools/st_flash.sh            compile the ST program, build the firmware and flash, all in one go
tools/openplc_flash.sh       the same for a project of the OpenPLC Editor
tools/openplc_arduino.sh     experimental: the same with Compile and Upload in the OpenPLC Editor
tools/lsp_compile.js         .st to C++ with the STruC++ compiler from the VS Code extension,
                             without opening VS Code
```

## Compiling and flashing

This is done with the VS Code extension of this repo, **Pico ECAT PLC**
([`tools/vscode-extension/`](tools/vscode-extension/)).

### Installing (once)

1. Install Git for Windows and VS Code.
2. In PowerShell, from the root folder of the repo:

   ```powershell
   powershell -ExecutionPolicy Bypass -File tools\install_extensions.ps1
   ```

   This installs that extension and the others it needs: the STruC++ compiler
   and "Raspberry Pi Pico".
3. In VS Code: Ctrl+Shift+P > `Developer: Reload Window`.
4. Open the [`firmware/`](firmware/) folder once, so that the "Raspberry Pi Pico" extension can
   install the pico-sdk and toolchain (in `~/.pico-sdk`).
   CMake then reports "No PLC program found": that is normal until the first Build or
   Flash of an ST project, which fills `firmware/generated/`.

### Using it

Click the Pico ECAT PLC icon in the activity bar:

| button | does |
|---|---|
| **New project**  | creates an ST project and opens it |
| **Open project** | opens a project from [`projects/`](projects/) or another folder |
| **Board: ...**   | choose the board of this project: W55RP20, RP2040, Pico 2 W, Pico 2 W + W5500 or W6300-EVB-Pico2 |
| **Build**        | compiles all `.st` files to C++ and builds the firmware |
| **Flash**        | the same, then loads the firmware over USB and starts it |

Board, Build and Flash appear as soon as a folder with `.st` files is open. Errors in the
ST code are listed in the Problems panel. The first time, the extension may ask for
the folder of this repo.

Changes to the firmware itself ([`firmware/`](firmware/), [`lib/ethercat/`](lib/ethercat/)) are included too: Build
and Flash always build everything that changed.

If the board is not found (e.g. the very first time): hold BOOTSEL while
plugging in the USB cable and drag `firmware/build/pico_ecat_plc.uf2` (RP2040:
`firmware/build-rp2040/`) onto the `RPI-RP2` drive; for the Pico 2 W the file in
`firmware/build-pico2w/` (with W5500: `firmware/build-pico2w-w5500/`) or, for the W6300-EVB-Pico2,
`firmware/build-w6300-pico2/` onto the `RP2350` drive.

More about projects, and the same from the command line: [`projects/README.md`](projects/README.md).

## Supported EtherCAT devices

Recognised by vendor and type number ([`lib/ethercat/src/ecat_io.c`](lib/ethercat/src/ecat_io.c)):

| device | function | value in the PLC |
|---|---|---|
| AMSAMOTION EC2-IO16T | 16 DI + 16 DO | bits |
| Beckhoff EL1xxx | digital inputs | bits |
| Beckhoff EL2xxx | digital outputs | bits |
| Beckhoff EL300x, EL310x | analog in ±10 V | mV |
| Beckhoff EL306x, EL316x | analog in 0-10 V | mV |
| Beckhoff EL301x, EL304x, EL311x, EL314x | analog in 0-20 mA | µA |
| Beckhoff EL302x, EL305x, EL312x, EL315x | analog in 4-20 mA | µA |
| other Beckhoff EL3xxx | analog in | raw 16-bit value |
| Beckhoff EL400x, EL410x | analog out 0-10 V | mV |
| Beckhoff EL403x, EL413x | analog out ±10 V | mV |
| Beckhoff EL401x, EL411x | analog out 0-20 mA | µA |
| Beckhoff EL402x, EL412x | analog out 4-20 mA | µA |
| other Beckhoff EL4xxx | analog out | raw 16-bit value |
| couplers such as the EK1100 | no I/O, allowed on the bus | - |

- Used on hardware: EC2-IO16T, EL1004, EL2004, EL3162, EL4002.
- Only simulated: EL2008, EL2809, EL2872, EL2889, EL2409, EL2489.
- The other types are recognised by their number but not tested. Special terminals such
  as the EL25xx (PWM/pulse) are treated as plain digital outputs.
- Limits: 16 slaves on the bus (couplers count), 32 DI and 32 DO per module, 16-bit
  analog channels only.
- CiA402 drives (StepperOnline AS715N): with the MC_ blocks of STruC++, see
  [`docs/how_it_works.txt`](docs/how_it_works.txt), 13. The bus then runs at 4 ms.
- Not supported: EL5xxx (encoder), EL6xxx (communication), EL7xxx (motor) and
  analog I/O of other makes. They get no addresses; see "Unknown slaves" in
  [`docs/how_it_works.txt`](docs/how_it_works.txt).
- Digital I/O of another make: add it with `ecat_io_type_add()`, see
  [`lib/ethercat/docs/io_api_usage.txt`](lib/ethercat/docs/io_api_usage.txt).

## Testing on the hardware

Serial monitor on the COM port of the W55RP20 (USB, any baud rate).
At startup: the slaves, the modules with their addresses (%IX/%QX/%IW/%QW) and
`PLC RUN`. Commands (1 key):

```
i  status: PLC, tasks, bus, modules, all variables with their address
v  values of the variables          m  monitor: changes every 200 ms
r  RUN     s  STOP (outputs 0)      u  to BOOTSEL       x  restart
0..7  switches %IX94.0..94.7 on/off
```

With [`projects/test/main.st`](projects/test/main.st) (see the table in [`projects/README.md`](projects/README.md)): switch on `m` and
operate the inputs. %QX1.6 blinks as soon as the PLC runs.
If an address does not match the bus, the PLC stays in STOP and reports which
address (`PLC_ADDRESS_CHECK` in `plc_config.h`).

Drives: first test step by step, see [`docs/how_it_works.txt`](docs/how_it_works.txt), 13.

The PLC also starts without an EtherCAT bus, with local GPIO pins as I/O: see
[`projects/README.md`](projects/README.md).

## Licence

Own code: [MIT](LICENSE). That is everything except the parts below, which keep their
own licence:

| part | licence |
|---|---|
| [`strucpp/`](strucpp/): runtime headers of STruC++, (c) Autonomy | GPL-3.0 with the STruC++ Runtime Library Exception, see [`strucpp/COPYING`](strucpp/COPYING), [`strucpp/COPYING.RUNTIME`](strucpp/COPYING.RUNTIME) and [`strucpp/LICENSE`](strucpp/LICENSE) |
| [`firmware/pico_sdk_import.cmake`](firmware/pico_sdk_import.cmake), (c) Raspberry Pi (Trading) Ltd. | BSD-3-Clause, text in the file |

Not in this repo, but used for the build: the STruC++ compiler (VS Code extension) and the
pico-sdk with its libraries.

**If you distribute firmware**, the licences of everything in it apply. The exception of
STruC++ is meant to allow programs under your own terms. A program that uses the `MC_`
blocks also contains OpenSML (GPL-3.0), from the library plcopen-softmotion of STruC++; it
has not been checked whether the exception covers that. This is not legal advice.

EtherCAT® is a registered trademark and patented technology, licensed by Beckhoff
Automation GmbH, Germany. CODESYS, OpenPLC, WIZnet, Raspberry Pi and other names belong to
their owners. This project is not affiliated with or endorsed by any of them.
