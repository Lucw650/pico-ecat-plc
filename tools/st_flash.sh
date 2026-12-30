#!/usr/bin/env bash
# st_flash.sh - ST program to the W55RP20, RP2040, Pico 2 W (+ W5500) or W6300-EVB-Pico2: ST -> C++ -> firmware -> flash.
#
# Usage (Git Bash, from any folder):
#   tools/st_flash.sh [options] [project folder | file in it]
# Without a project: the only one in projects/; if there are more, it lists them.
# Options:
#   -n   do not flash (only compile and build)
#   -b board   w55rp20 (EtherCAT + GPIO), rp2040 (Raspberry Pi Pico, GPIO only),
#              pico2w (Raspberry Pi Pico 2 W, GPIO only), pico2w_w5500
#              (Pico 2 W with an external W5500, EtherCAT + GPIO) or w6300_pico2
#              (WIZnet W6300-EVB-Pico2, EtherCAT + GPIO);
#              default: the board in <project>/plc_board.txt (written by the
#              Board button in VS Code), without that file w55rp20
#   -g folder  use the C++ in this folder instead of step 1 (tools/openplc_flash.sh)
#
# Project: all .st files in projects/<name>/ and its subfolders are
# compiled together, e.g. main.st + function blocks in their own files.
# At most 1 file contains the CONFIGURATION; that is the main file. Without a
# CONFIGURATION a default one is generated: every PROGRAM on one task of
# DEFAULT_TASK_MS (instance INST_<name>). A given file or folder outside projects/
# becomes a project of its own (its folder).
# The clock byte (VAR_GLOBAL CLOCK AT %IB93 : BYTE), and the clock bits that a
# VAR_EXTERNAL asks for (Clock_1Hz, ... see projects/README.md), are added to the
# CONFIGURATION when the project does not declare it.
#
# Library: the blocks in lib/st/ (ETC_AxisDS402, ETC_CO_SdoWrite, ...) can be used in every
# project without copying. They are in lib/stlib/pico-ecat.stlib, which step 1 makes again
# when a file in lib/st/ has changed.
#
# Steps:
#   1. ST -> C++ with the STruC++ compiler from the VS Code extension. Only
#      when that succeeds is firmware/generated/ replaced (old files removed: no
#      duplicate CONFIGURATION after a file rename).
#   2. build the firmware (cmake + ninja from ~/.pico-sdk).
#   3. flash with picotool: puts a running firmware into BOOTSEL itself (over
#      USB), loads the .uf2 and restarts. An open serial monitor may stay
#      open; it has to reconnect afterwards.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PICO="$HOME/.pico-sdk"
CODE_EXE="$LOCALAPPDATA/Programs/Microsoft VS Code/Code.exe"
LIB_NAME=pico-ecat@1.0.1 # library made from lib/st/
DEFAULT_TASK_MS=10      # task interval of the generated default CONFIGURATION

flash=1
BOARD=""
CPP=""
while getopts "nb:g:h" opt; do
    case $opt in
        n) flash=0 ;;
        b) BOARD="$OPTARG" ;;
        g) CPP="$OPTARG" ;;
        *) sed -n '2,38p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2 ;;
    esac
done
shift $((OPTIND - 1))
step() { echo; echo "== $* =="; }
fail() { echo; echo "FAILED: $*" >&2; exit 1; }

# ---- project folder and main file ----
# The argument may be a Windows path (VS Code) and any file in the project.
PROJECTS="$ROOT/projects"
ARG="${1:-}"
if [ -z "$ARG" ]; then
    mapfile -t ALL < <(find "$PROJECTS" -mindepth 1 -maxdepth 1 -type d ! -name '.*' 2>/dev/null | sort)
    if [ ${#ALL[@]} -ne 1 ]; then
        [ ${#ALL[@]} -eq 0 ] || printf '  tools/st_flash.sh projects/%s\n' "${ALL[@]##*/}" >&2
        fail "no project given (${#ALL[@]} in projects/)"
    fi
    ARG="${ALL[0]}"
fi
ARG="$(cygpath -u "$ARG" 2>/dev/null || echo "$ARG")"
[ -e "$ARG" ] || fail "not found: $ARG"
ARG="$(cd "$(dirname "$ARG")" && pwd)/$(basename "$ARG")"
case "$ARG/" in
    "$PROJECTS/") fail "projects/ holds several projects: give the folder of 1 project" ;;
    "$PROJECTS/"*)                                       # projects/<name>/ = 1 project
        name="${ARG#"$PROJECTS/"}"; PROJ="$PROJECTS/${name%%/*}"
        [ -d "$PROJ" ] || fail "not in a project folder: $ARG" ;;
    *) if [ -d "$ARG" ]; then PROJ="$ARG"; else PROJ="$(dirname "$ARG")"; fi ;;
esac
mapfile -t FILES < <(find "$PROJ" \( -name generated -o -name build -o -name '.*' ! -name . \) -prune \
    -o -type f \( -iname '*.st' -o -iname '*.iecst' \) -print | sort)
[ ${#FILES[@]} -gt 0 ] || fail "no .st files in $PROJ"
mapfile -t MAIN < <(grep -l -i -E '^[[:space:]]*CONFIGURATION[[:space:]]' "${FILES[@]}" 2>/dev/null || true)
if [ ${#MAIN[@]} -gt 1 ]; then
    printf '  %s\n' "${MAIN[@]}" >&2
    fail "more than 1 file with a CONFIGURATION in $PROJ (listed above); only 1 is allowed"
fi

# ---- board ----
BOARD_FILE="$PROJ/plc_board.txt"
if [ -z "$BOARD" ] && [ -f "$BOARD_FILE" ]; then
    BOARD="$(tr -d '[:space:]' < "$BOARD_FILE")"
    [ -n "$BOARD" ] || fail "$BOARD_FILE is empty: must be w55rp20, rp2040, pico2w, pico2w_w5500 or w6300_pico2"
fi
BOARD="${BOARD:-w55rp20}"; BOARD="${BOARD,,}"
case "$BOARD" in                            # a build folder per board: no full rebuild on a switch
    w55rp20) BUILD_NAME=build;        DRIVE=RPI-RP2 ;;
    rp2040)  BUILD_NAME=build-rp2040; DRIVE=RPI-RP2 ;;
    pico2w)  BUILD_NAME=build-pico2w; DRIVE=RP2350 ;;
    pico2w_w5500) BUILD_NAME=build-pico2w-w5500; DRIVE=RP2350 ;;
    w6300_pico2)  BUILD_NAME=build-w6300-pico2; DRIVE=RP2350 ;;
    *) fail "unknown board '$BOARD': must be w55rp20, rp2040, pico2w, pico2w_w5500 or w6300_pico2" ;;
esac

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

if [ ${#MAIN[@]} -eq 1 ]; then
    ST="${MAIN[0]}"
else
    # No CONFIGURATION: generate a default one with every PROGRAM on 1 task.
    # Comments are removed first: a line in one may start with the word "program".
    mapfile -t PROGS < <(perl -0777 -ne 's{\(\*.*?\*\)|/\*.*?\*/|//[^\n]*}{ }gs; print "$_\n"' "${FILES[@]}" \
        | grep -i -o -E '^[[:space:]]*PROGRAM[[:space:]]+[A-Za-z_][A-Za-z0-9_]*' \
        | awk '{ print $2 }' | awk '!seen[toupper($0)]++')
    [ ${#PROGS[@]} -gt 0 ] || fail "no PROGRAM and no CONFIGURATION in $PROJ"
    ST="$TMP/default_config.st"
    {
        echo "(* generated by tools/st_flash.sh: no CONFIGURATION in the project *)"
        echo "CONFIGURATION DEFAULT_CONFIG"
        echo "  RESOURCE RES0 ON PLC"
        echo "    TASK DEFAULT_TASK(INTERVAL := T#${DEFAULT_TASK_MS}ms, PRIORITY := 1);"
        for p in "${PROGS[@]}"; do
            echo "    PROGRAM INST_${p^^} WITH DEFAULT_TASK : $p;"
        done
        echo "  END_RESOURCE"
        echo "END_CONFIGURATION"
    } > "$ST"
    echo "no CONFIGURATION: default generated, task ${DEFAULT_TASK_MS} ms for: ${PROGS[*]}"
fi

# ---- 1. ST -> C++ ----
if [ ${#MAIN[@]} -eq 1 ]; then LABEL="${ST#$PROJ/}"; else LABEL="default CONFIGURATION (generated)"; fi
if [ -n "$CPP" ]; then
step "1. C++ from $CPP"
OUT="$CPP"
else
step "1. $LABEL -> C++ (project $PROJ)"
SERVER="$(ls -d "$HOME"/.vscode/extensions/autonomylogic.strucpp-vscode-*/out/server.js 2>/dev/null | sort -V | tail -1)"
[ -n "$SERVER" ] || fail "STruC++ extension not found in ~/.vscode/extensions"
[ -x "$CODE_EXE" ] || fail "VS Code not found: $CODE_EXE"
OUT="$TMP/out"
LIBS="$ROOT/lib/stlib"
LIB_ST="$(ls "$ROOT"/lib/st/*.st | head -1)"
ELECTRON_RUN_AS_NODE=1 "$CODE_EXE" "$ROOT/tools/lsp_compile.js" "$SERVER" "$LIB_ST" "$LIBS" --workspace --lib="$LIB_NAME" \
    || fail "error in the library lib/st (see ERROR lines above)"
ELECTRON_RUN_AS_NODE=1 "$CODE_EXE" "$ROOT/tools/lsp_compile.js" "$SERVER" "$ST" "$OUT" "--workspace=$(cygpath -w "$PROJ")" "--libs=$(cygpath -w "$LIBS")" --clock \
    || fail "error in the ST code (see ERROR lines above)"
fi
ls "$OUT"/*.cpp >/dev/null 2>&1 || fail "no C++ generated"
GEN="$ROOT/firmware/generated"
mkdir -p "$GEN"
for f in "$GEN"/*.cpp "$GEN"/*.hpp; do
    [ -e "$OUT/${f##*/}" ] || rm -f "$f"
done
for f in "$OUT"/*.cpp "$OUT"/*.hpp; do      # unchanged files: leave them, no rebuild
    cmp -s "$f" "$GEN/${f##*/}" || cp "$f" "$GEN/"
done
echo "firmware/generated: $(cd "$GEN" && ls | tr '\n' ' ')"

# ---- 2. firmware ----
step "2. build firmware for board $BOARD"
CMAKE_BIN="$(ls -d "$PICO"/cmake/v*/bin 2>/dev/null | sort -V | tail -1)"
NINJA_BIN="$(ls -d "$PICO"/ninja/v* 2>/dev/null | sort -V | tail -1)"
GCC_BIN="$(ls -d "$PICO"/toolchain/*/bin 2>/dev/null | sort -V | tail -1)"
[ -n "$CMAKE_BIN" ] && [ -n "$NINJA_BIN" ] && [ -n "$GCC_BIN" ] || fail "pico-sdk tools not found in $PICO"
export PATH="$CMAKE_BIN:$NINJA_BIN:$GCC_BIN:$PATH"
FW="$ROOT/firmware"
BUILD="$FW/$BUILD_NAME"
# Also when the build folder still points to another PLC_GEN_DIR.
GEN_M="$(cygpath -m "$GEN")"
# Compare in bash: grep 3.0 of Git Bash crashes on -i together with -F.
GEN_OLD="$(sed -n 's/^PLC_GEN_DIR:PATH=//p' "$BUILD/CMakeCache.txt" 2>/dev/null | tr -d '\r' || true)"
BOARD_OLD="$(sed -n 's/^PLC_BOARD:STRING=//p' "$BUILD/CMakeCache.txt" 2>/dev/null | tr -d '\r' || true)"
if [ ! -f "$BUILD/build.ninja" ] || [ "${GEN_OLD,,}" != "${GEN_M,,}" ] || [ "$BOARD_OLD" != "$BOARD" ]; then
    cmake -S "$FW" -B "$BUILD" -G Ninja "-DPLC_GEN_DIR:PATH=$GEN_M" "-DPLC_BOARD:STRING=$BOARD" >/dev/null || fail "cmake"
fi
ninja -C "$BUILD" || fail "firmware does not build"
UF2="$BUILD/pico_ecat_plc.uf2"
arm-none-eabi-size "$BUILD/pico_ecat_plc.elf" | tail -1 | \
    awk '{ printf "code %.1f KB, RAM %.1f KB\n", ($1+$2)/1024, ($2+$3)/1024 }'

# ---- 3. flash ----
if [ $flash = 0 ]; then
    echo; echo "DONE (not flashed): $UF2"
    exit 0
fi
step "3. flash (board $BOARD)"
PICOTOOL="$(ls "$PICO"/picotool/*/picotool/picotool.exe 2>/dev/null | sort -V | tail -1)"
[ -n "$PICOTOOL" ] || fail "picotool not found in $PICO/picotool"
if ! "$PICOTOOL" load -f -x "$UF2"; then
    echo >&2
    echo "picotool could not reach the board. By hand:" >&2
    echo "  'u' in the serial console (or hold BOOTSEL while plugging in)," >&2
    echo "  then drag $UF2 onto the $DRIVE drive." >&2
    exit 1
fi
echo; echo "DONE: flashed and started. Reconnect the serial monitor; 'i' = status."
