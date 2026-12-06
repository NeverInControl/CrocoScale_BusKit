#!/usr/bin/env bash
# Portable Yosys/Slang + yosys-smtbmc Formal Runner (Single-Clock & Multi-Clock CDC)
# Supports BMC, Cover Reachability, and Unbounded Temporal k-Induction.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

TOP=""
MODE="bmc"
DEPTH=16
SOLVER="yices"
WORK_DIR=""
MULTICLOCK=0
YS_EXTRA=""
FILES=()

usage() {
    echo "Usage: $0 --top <module> [--mode bmc|cover|induct|all] [--depth N] [--solver yices|z3] [--multiclock] [--ys-extra '<cmd>'] [--work dir] --files <f1> [f2 ...]"
    exit 1
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --top)        TOP="$2"; shift 2 ;;
        --mode)       MODE="$2"; shift 2 ;;
        --depth)      DEPTH="$2"; shift 2 ;;
        --solver)     SOLVER="$2"; shift 2 ;;
        --work)       WORK_DIR="$2"; shift 2 ;;
        --multiclock) MULTICLOCK=1; shift ;;
        --ys-extra)   YS_EXTRA="$2"; shift 2 ;;
        --files)      shift; while [[ $# -gt 0 && "$1" != --* ]]; do FILES+=("$1"); shift; done ;;
        *)            echo "Unknown option: $1"; usage ;;
    esac
done

[[ -z "$TOP" || ${#FILES[@]} -eq 0 ]] && usage
[[ -z "$WORK_DIR" ]] && WORK_DIR="$KIT_ROOT/build/formal_${TOP}"
mkdir -p "$WORK_DIR"

if ! command -v yosys >/dev/null 2>&1; then
    set +u
    [[ -f "$HOME/custom_functions/custom_functions.sh" ]] && source "$HOME/custom_functions/custom_functions.sh"
    command -v pyenv >/dev/null 2>&1 && pyenv Yosys >/dev/null 2>&1 || true
    set -u
fi

PROP_FILES=("$KIT_ROOT/formal/f_axil_props.sv" "$KIT_ROOT/formal/f_axi4_props.sv")
if [[ "$MULTICLOCK" -eq 1 ]]; then
    PROP_FILES+=("$KIT_ROOT/formal/f_cdc_props.sv")
fi
SMT2="$WORK_DIR/${TOP}.smt2"

if [[ "$MULTICLOCK" -eq 1 ]]; then
    echo "=== [buskit_verif][formal-cdc] Elaborating $TOP (multiclock clk2fflogic, mode=$MODE, depth=$DEPTH, solver=$SOLVER) ==="
    yosys -q -p "
        read_verilog -sv -formal -DFORMAL -I$KIT_ROOT/pkg -I$KIT_ROOT/formal $KIT_ROOT/formal/f_cdc_props.sv ${FILES[*]};
        hierarchy -check -top $TOP;
        proc;
        ${YS_EXTRA}
        opt -fast;
        memory -nomap;
        opt -fast;
        clk2fflogic;
        opt_clean;
        write_smt2 -wires $SMT2;
    "
    SMT_FLAGS=("--presat")
else
    echo "=== [buskit_verif][formal] Elaborating $TOP (mode=$MODE, depth=$DEPTH, solver=$SOLVER) ==="
    yosys -m slang -q -p "
        read_slang -DFORMAL --top $TOP -I $KIT_ROOT/pkg -I $KIT_ROOT/formal ${PROP_FILES[*]} ${FILES[*]};
        prep -top $TOP;
        ${YS_EXTRA}
        async2sync;
        dffunmap;
        write_smt2 -wires $SMT2;
    "
    SMT_FLAGS=()
fi

run_bmc() {
    echo "--- Running BMC (depth $DEPTH) ---"
    yosys-smtbmc "${SMT_FLAGS[@]}" -s "$SOLVER" -t "$DEPTH" --dump-vcd "$WORK_DIR/${TOP}_bmc_cex.vcd" "$SMT2"
    echo "[PASS] BMC: $TOP (depth $DEPTH)"
}

run_cover() {
    echo "--- Running Cover Reachability (depth $DEPTH) ---"
    yosys-smtbmc "${SMT_FLAGS[@]}" -c -s "$SOLVER" -t "$DEPTH" --dump-vcd "$WORK_DIR/${TOP}_cover_%n.vcd" "$SMT2"
    echo "[PASS] Cover Witnesses: $TOP"
}

run_induct() {
    echo "--- Running Base-Case BMC + Unbounded Temporal k-Induction (k=$DEPTH) ---"
    yosys-smtbmc "${SMT_FLAGS[@]}" -s "$SOLVER" -t "$DEPTH" --dump-vcd "$WORK_DIR/${TOP}_base_cex.vcd" "$SMT2"
    yosys-smtbmc "${SMT_FLAGS[@]}" -i -s "$SOLVER" -t "$DEPTH" --dump-vcd "$WORK_DIR/${TOP}_ind_cex.vcd" "$SMT2"
    echo "[PASS] Unbounded k-Induction (t=0..inf): $TOP (k=$DEPTH)"
}

case "$MODE" in
    bmc)    run_bmc ;;
    cover)  run_cover ;;
    induct) run_induct ;;
    all)    run_cover; run_induct ;;
    *)      echo "Unsupported --mode: $MODE"; usage ;;
esac
