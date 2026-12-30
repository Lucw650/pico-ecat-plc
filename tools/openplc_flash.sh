#!/usr/bin/env bash
# openplc_flash.sh - project of the OpenPLC Editor to the board: project -> ST -> C++ -> firmware -> flash.
#
# Usage (Git Bash, from any folder):
#   tools/openplc_flash.sh [options] <project folder of the OpenPLC Editor | file in it>
# Options: those of st_flash.sh, e.g.
#   -n         do not flash (only compile and build)
#   -b board   w55rp20 (default), rp2040, pico2w, pico2w_w5500 or w6300_pico2. The board chosen
#              in the editor is not used. A file plc_board.txt in the project works too.
#
# Takes the tasks, program instances and global variables from project.json and gives everything
# to st_flash.sh. Save the project in the editor first. The project is not changed.
#
# Ladder only works with Compile in the editor itself (tools/openplc_arduino.sh), which calls this
# script with -s <folder with the C++ the editor made>. With FBD, SFC, IL, Python or C++ blocks,
# global variable lists, remote devices or an unknown library it stops with a message.
# See projects/README.md.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CODE_EXE="$LOCALAPPDATA/Programs/Microsoft VS Code/Code.exe"
fail() { echo; echo "FAILED: $*" >&2; exit 1; }
usage() { sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2; }

opts=()
SRC=""; ladder=()
while getopts "nb:s:h" opt; do
    case $opt in
        n) opts+=(-n) ;;
        b) opts+=(-b "$OPTARG") ;;
        s) SRC="$OPTARG"; ladder=(--ladder) ;;
        *) usage ;;
    esac
done
shift $((OPTIND - 1))
[ $# -eq 1 ] || usage

# ---- project folder: the first one upwards with a project.json ----
ARG="$(cygpath -u "$1" 2>/dev/null || echo "$1")"
[ -e "$ARG" ] || fail "not found: $1"
[ -d "$ARG" ] || ARG="$(dirname "$ARG")"
PROJ="$(cd "$ARG" && pwd)"
while [ ! -f "$PROJ/project.json" ]; do
    [ "$PROJ" != / ] && [ "$PROJ" != "$(dirname "$PROJ")" ] || fail "no project of the OpenPLC Editor (project.json) in $1"
    PROJ="$(dirname "$PROJ")"
done

# ---- project -> .st files in a temporary folder ----
[ -x "$CODE_EXE" ] || fail "VS Code not found: $CODE_EXE"
EXT="$(ls -d "$HOME"/.vscode/extensions/autonomylogic.strucpp-vscode-* 2>/dev/null | sort -V | tail -1)"
[ -n "$EXT" ] || fail "STruC++ extension not found in ~/.vscode/extensions"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
echo "== 0. OpenPLC Editor project $PROJ =="
ELECTRON_RUN_AS_NODE=1 "$CODE_EXE" "$ROOT/tools/openplc_project.js" ${ladder[@]+"${ladder[@]}"} "$PROJ" "$WORK" "$ROOT/lib/stlib" "$EXT/bundled-libs" \
    || fail "this project cannot run on the board (see ERROR lines above)"

# ---- ladder: the C++ of the editor, only the program and not its Arduino files ----
if [ -f "$WORK/editor_cpp" ]; then
    echo "ladder: with the C++ that the editor made"
    mkdir "$WORK/generated"
    cp "$SRC"/generated.hpp "$SRC"/configuration.cpp "$SRC"/pou_*.cpp "$WORK/generated/" || fail "no C++ of the editor in $SRC"
    opts+=(-g "$WORK/generated")
fi

# ---- the rest: st_flash.sh; messages name the files of the project, not the copies ----
WORK_U="$WORK" WORK_W="$(cygpath -w "$WORK")" PROJ_U="$PROJ" PROJ_W="$(cygpath -w "$PROJ")"
export WORK_U WORK_W PROJ_U PROJ_W
bash "$ROOT/tools/st_flash.sh" ${opts[@]+"${opts[@]}"} "$WORK" 2>&1 | perl -pe '
    BEGIN { $| = 1 }
    s/\Q$ENV{WORK_W}\E\\openplc_config\.st(:\d+:\d+:)/$ENV{PROJ_W}\\project.json (as ST, line$1)/gi;
    s/\Q$ENV{WORK_W}\E/$ENV{PROJ_W}/gi; s/\Q$ENV{WORK_U}\E/$ENV{PROJ_U}/g; s/\.dt\.st\b/.dt/g' \
    || exit 1
