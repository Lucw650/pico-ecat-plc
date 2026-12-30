#!/usr/bin/env bash
# openplc_arduino.sh - EXPERIMENT: Compile and Upload in the OpenPLC Editor for the W55RP20.
#
# Usage (Git Bash):
#   tools/openplc_arduino.sh install     the board "Raspberry Pico W" of the editor gives our firmware
#   tools/openplc_arduino.sh remove      back to normal
#   tools/openplc_arduino.sh status
#   tools/openplc_arduino.sh add-io <project folder>     once per project, with the project closed
# Then in the editor: device Raspberry Pico W, the serial port of the board, Compile / Upload.
#
# add-io: the editor refuses addresses that no pin or device of the board has. This adds a remote
# device "pico_ecat" with %IX0.0..7.7, %QX0.0..7.7, %IW0..15 and %QW0..15. It is never used: the
# firmware finds the EtherCAT modules itself. Other addresses (%IX200.0, %IW300, ...) are refused.
#
# How: the editor builds with arduino-cli. install writes boards.local.txt (the file of the Arduino
# platform for own changes) into the rp2040 core of the editor. For this one board it replaces
#   - the link step: tools/openplc_flash.sh -n on the project, its .elf instead of the Arduino one.
#     The Arduino sources are still compiled, but not used;
#   - the upload: first 's' (STOP) to the PLC, then picotool.
# Nothing else changes, but a real Pico W cannot be used in the editor until remove. An update of
# the rp2040 core removes the change: install again. The editor's online debugger does not work.
#
# Called by arduino-cli:
#   openplc_arduino.sh link <sketch folder> <output without extension>
#   openplc_arduino.sh upload <port> <.uf2>
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BOARD=rpipicow
MARK="# pico-ecat-plc: made by tools/openplc_arduino.sh"
fail() { echo "FAILED: $*" >&2; exit 1; }

core_dir() {
    local d
    d="$(ls -d "$(cygpath -u "$APPDATA")"/open-plc-editor/arduino/data/packages/rp2040/hardware/rp2040/*/ 2>/dev/null | sort -V | tail -1)"
    [ -n "$d" ] || fail "rp2040 core not found: compile once for a Pico in the OpenPLC Editor"
    echo "${d%/}"
}

case "${1:-}" in
install)
    F="$(core_dir)/boards.local.txt"
    [ ! -f "$F" ] || grep -qF "$MARK" "$F" || fail "$F already exists and is not ours"
    BASH_EXE="$(cygpath -m "$(cygpath -w /)")/bin/bash.exe"; BASH_EXE="${BASH_EXE//\/\///}"
    [ -f "$BASH_EXE" ] || fail "not found: $BASH_EXE"
    ME="\"$BASH_EXE\" \"$(cygpath -m "$ROOT")/tools/openplc_arduino.sh\""
    cat > "$F" <<EOF
$MARK
# Remove: tools/openplc_arduino.sh remove (or delete this file)
$BOARD.recipe.c.combine.pattern=$ME link "{build.source.path}" "{build.path}/{build.project_name}"
$BOARD.menu.uploadmethod.default.upload.tool=picoecat
$BOARD.menu.uploadmethod.default.upload.tool.default=picoecat
$BOARD.upload.use_1200bps_touch=false
$BOARD.upload.wait_for_upload_port=false
$BOARD.tools.picoecat.upload.protocol=picotool
$BOARD.tools.picoecat.upload.params.verbose=
$BOARD.tools.picoecat.upload.params.quiet=
$BOARD.tools.picoecat.upload.pattern=$ME upload "{serial.port}" "{build.path}/{build.project_name}.uf2"
EOF
    echo "installed: $F" ;;
remove)
    F="$(core_dir)/boards.local.txt"
    [ -f "$F" ] || { echo "not installed"; exit 0; }
    grep -qF "$MARK" "$F" || fail "$F is not ours: not removed"
    rm "$F"; echo "removed: $F" ;;
status)
    F="$(core_dir)/boards.local.txt"
    if [ -f "$F" ] && grep -qF "$MARK" "$F"; then echo "installed: $F"; else echo "not installed"; fi ;;

add-io)
    [ $# -eq 2 ] || fail "usage: tools/openplc_arduino.sh add-io <project folder>"
    PROJ="$(cygpath -u "$2")"
    [ -f "$PROJ/project.json" ] || fail "no project.json in $2"
    F="$PROJ/devices/remote/pico_ecat.json"
    [ ! -e "$F" ] || { echo "already there: $F"; exit 0; }
    # group <name> <function code> <number> <address prefix> <1 = bits> <type>
    group() {
        local i a sep=""
        printf '{"id":"%s","name":"%s","functionCode":"%s","cycleTime":100,"offset":"0","length":%d,"errorHandling":"keep-last-value","ioPoints":[' "$1" "$1" "$2" "$3"
        for ((i = 0; i < $3; i++)); do
            if [ "$5" = 1 ]; then a="$4$((i / 8)).$((i % 8))"; else a="$4$i"; fi
            printf '%s\n{"id":"%s_%d","name":"%s_%d","type":"%s","iecLocation":"%s","alias":""}' "$sep" "$1" $i "$1" $i "$6" "$a"
            sep=","
        done
        printf ']}'
    }
    mkdir -p "$(dirname "$F")"
    {
        printf '{"name":"pico_ecat","protocol":"modbus-tcp","modbusTcpConfig":{"transport":"rtu","serialPort":"Serial1",'
        printf '"baudRate":115200,"parity":"N","stopBits":1,"dataBits":8,"timeout":1000,"slaveId":1,"ioGroups":[\n'
        group DI 2 64 %IX 1 "Digital Input"; echo ,
        group DO 15 64 %QX 1 "Digital Output (Multiple Coils)"; echo ,
        group AI 4 16 %IW 0 "Analog Input"; echo ,
        group AO 16 16 %QW 0 "Analog Output (Multiple Registers)"
        printf ']}}\n'
    } > "$F"
    echo "added: $F" ;;

link)
    # <project>/build/<board>/examples/Baremetal
    SKETCH="$(cygpath -u "$2")"; OUT="$(cygpath -u "$3")"
    PROJ="$(cd "$SKETCH/../../../.." && pwd)"
    [ -f "$PROJ/project.json" ] || fail "no project.json in $PROJ"
    DIR=build
    if [ -f "$PROJ/plc_board.txt" ]; then
        case "$(tr -d '[:space:]' < "$PROJ/plc_board.txt")" in
            w55rp20) ;;
            rp2040) DIR=build-rp2040 ;;
            *) fail "plc_board.txt: from the editor only w55rp20 and rp2040; use tools/openplc_flash.sh" ;;
        esac
    fi
    echo "pico-ecat-plc: firmware instead of the Arduino program"
    rm -f "$OUT.elf"
    bash "$ROOT/tools/openplc_flash.sh" -n "$PROJ"
    cp "$ROOT/firmware/$DIR/pico_ecat_plc.elf" "$OUT.elf" ;;

upload)
    PORT="$2"; UF2="$(cygpath -u "$3")"
    [ -f "$UF2" ] || fail "not found: $UF2"
    PICOTOOL="$(ls "$HOME"/.pico-sdk/picotool/*/picotool/picotool.exe 2>/dev/null | sort -V | tail -1)"
    [ -n "$PICOTOOL" ] || fail "picotool not found in ~/.pico-sdk"
    # Stop the PLC first: flashing resets the board in the middle of a movement.
    PLC_PORT="$PORT" powershell.exe -NoProfile -Command '
        try {
            $p = New-Object IO.Ports.SerialPort $env:PLC_PORT, 115200; $p.DtrEnable = $true; $p.WriteTimeout = 1000; $p.Open()
            Start-Sleep -Milliseconds 200; $null = $p.ReadExisting(); $p.Write("s"); $t = ""
            foreach ($i in 1..15) { Start-Sleep -Milliseconds 100; $t += $p.ReadExisting() }
            $p.Close()
            if ($t -match "STOP") { "PLC stopped" } else { "NOTE: no answer to STOP on $env:PLC_PORT" }
        } catch { "NOTE: PLC not stopped: $($_.Exception.Message)" }' || true
    "$PICOTOOL" load -f -x "$UF2"
    echo "pico-ecat-plc: flashed and started" ;;
*)  sed -n '2,/^set /{/^#/p}' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
