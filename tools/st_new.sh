#!/usr/bin/env bash
# st_new.sh - create a new, empty ST project and open it.
#
# Usage (Git Bash, from any folder; or the VS Code user task "New ST project"):
#   tools/st_new.sh [options] <name>
# Options:
#   -n         do not open the project in VS Code
#   -d folder  existing folder to create <name>/ in; default projects/
#
# The project gets a main.st (empty PROGRAM + CONFIGURATION) and the Flash and
# Build buttons of tools/st_template/. An existing folder is never changed.
# Outside projects/ the buttons get the full path of this repo: after moving
# the repo, correct it in <name>/.vscode/tasks.json.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fail() { echo "FAILED: $*" >&2; exit 1; }

open=1
PARENT=""
while getopts "nd:h" opt; do
    case $opt in
        n) open=0 ;;
        d) PARENT="$OPTARG"; [ -n "$PARENT" ] || fail "-d: no folder given" ;;
        *) sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2 ;;
    esac
done
shift $((OPTIND - 1))

NAME="${1:-}"
[ -n "$NAME" ] || fail "no project name given"
[[ "$NAME" =~ ^[A-Za-z][A-Za-z0-9_-]*$ ]] \
    || fail "invalid name '$NAME': start with a letter, then only letters, digits, _ and -"
# TOOLS_ROOT: how the buttons find the repo, seen from the project folder.
TOOLS_ROOT='${workspaceFolder}/../..'
if [ -z "$PARENT" ]; then
    PARENT="$ROOT/projects"
else
    PARENT="$(cygpath -u "$PARENT")"
    [ -d "$PARENT" ] || fail "folder not found: $PARENT"
    PARENT="$(cd "$PARENT" && pwd)"
    low="${PARENT,,}/"; root="${ROOT,,}"
    case "$low" in
        "$root/projects/") ;;
        "$root/projects/"*) fail "not inside another project: $PARENT" ;;
        *) TOOLS_ROOT="$(cygpath -m "$ROOT")" ;;
    esac
fi
PROJ="${PARENT%/}/$NAME"
[ ! -e "$PROJ" ] || fail "already exists: $PROJ"
SRC="$ROOT/tools/st_template"
[ -f "$SRC/tasks.json" ] && [ -f "$SRC/settings.json" ] || fail "tasks.json or settings.json missing in $SRC"

# The template is made for projects/<name>/; elsewhere it needs the full path of the repo.
TOOLS_SED="$(printf '%s' "$TOOLS_ROOT" | sed 's/[&|\\]/\\&/g')"
TASKS="$(sed 's|\${workspaceFolder}/\.\./\.\.|'"$TOOLS_SED"'|g' "$SRC/tasks.json")"

mkdir -p "$PROJ/.vscode"
printf '%s\n' "$TASKS" > "$PROJ/.vscode/tasks.json"
cp "$SRC/settings.json" "$PROJ/.vscode/settings.json"
cat > "$PROJ/main.st" <<'ST'
PROGRAM main
  VAR
  END_VAR

END_PROGRAM

CONFIGURATION CONFIG0
  VAR_GLOBAL
    (* Clock byte and its bits, see projects/README.md. Use: VAR_EXTERNAL Clock_1Hz : BOOL; END_VAR *)
    CLOCK         AT %IB93   : BYTE;
    Clock_10Hz    AT %IX93.0 : BOOL;
    Clock_5Hz     AT %IX93.1 : BOOL;
    Clock_2_5Hz   AT %IX93.2 : BOOL;
    Clock_2Hz     AT %IX93.3 : BOOL;
    Clock_1_25Hz  AT %IX93.4 : BOOL;
    Clock_1Hz     AT %IX93.5 : BOOL;
    Clock_0_625Hz AT %IX93.6 : BOOL;
    Clock_0_5Hz   AT %IX93.7 : BOOL;
  END_VAR
  RESOURCE RES0 ON PLC
    TASK FAST(INTERVAL := T#10ms, PRIORITY := 1);
    PROGRAM INST_MAIN WITH FAST : main;
  END_RESOURCE
END_CONFIGURATION
ST
echo "created: $PROJ"

if [ $open = 1 ]; then
    CODE="$LOCALAPPDATA/Programs/Microsoft VS Code/bin/code"
    [ -f "$CODE" ] || fail "VS Code not found: $CODE (the project itself was created)"
    "$CODE" -n "$(cygpath -w "$PROJ")" "$(cygpath -w "$PROJ/main.st")"
fi
