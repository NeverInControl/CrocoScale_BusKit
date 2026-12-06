#!/usr/bin/env bash
# Portable Icarus Verilog (-g2012) Runner for CrocoScale_BusKit
# Verifies open-source simulator compatibility for all BFMs, monitors, and DUTs.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

TOP=""
WORK_DIR=""
PLUSARGS=()
FILES=()

usage() {
    echo "Usage: $0 --top <tb_module> [--work dir] [--plusarg KEY=VAL ...] --files <f1> [f2 ...]"
    exit 1
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --top)     TOP="$2"; shift 2 ;;
        --work)    WORK_DIR="$2"; shift 2 ;;
        --plusarg) PLUSARGS+=("+$2"); shift 2 ;;
        --files)   shift; while [[ $# -gt 0 && "$1" != --* ]]; do FILES+=("$1"); shift; done ;;
        *)         echo "Unknown option: $1"; usage ;;
    esac
done

[[ -z "$TOP" || ${#FILES[@]} -eq 0 ]] && usage
[[ -z "$WORK_DIR" ]] && WORK_DIR="$KIT_ROOT/build/iverilog_${TOP}"
mkdir -p "$WORK_DIR"

KIT_SRCS=()
while IFS= read -r line; do
    line="${line%%#*}"
    line="$(echo "$line" | xargs)"
    [[ -n "$line" ]] && KIT_SRCS+=("$KIT_ROOT/$line")
done < "$KIT_ROOT/filelists/buskit_vip.f"

echo "=== [buskit_verif][iverilog] Compiling $TOP (-g2012) ==="
iverilog -g2012 -s "$TOP" -I "$KIT_ROOT/pkg" \
    -o "$WORK_DIR/${TOP}.vvp" \
    "${KIT_SRCS[@]}" "${FILES[@]}"

echo "=== [buskit_verif][vvp] Running $TOP ==="
SIM_LOG="$WORK_DIR/${TOP}_vvp.log"
vvp "$WORK_DIR/${TOP}.vvp" "${PLUSARGS[@]}" | tee "$SIM_LOG"
if grep -Eq '\[FAIL\]|\[ERROR\]|Fatal:' "$SIM_LOG"; then
    echo "[FAIL] Icarus Verilog reported errors in $TOP (see $SIM_LOG)"
    exit 1
fi
echo "[PASS] Icarus Verilog simulation complete: $TOP"
