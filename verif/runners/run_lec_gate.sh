#!/usr/bin/env bash
# Portable 2-Stage Unbounded RTL-to-Standard-Cell Gate LEC Runner (Yosys/Slang)
#   Stage 0: 0-Latch + 0-Combinational-Loop (scc -expect 0) lint gate
#   Stage 1: RTL Gold === Post-dfflibmap (unbounded equiv_induct)
#   Stage 2: Post-dfflibmap === Post-ABC Mapped Gate Netlist (FF cutpoint SAT)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

PDK_ROOT="${PDK_ROOT:-$HOME/.ciel/ihp-sg13/ihp-sg13cmos5l}"
LIB="${LIB:-$PDK_ROOT/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib}"
PREFIX="sg13cmos5l_"
TOP=""
PARAMS=""
WORK_DIR=""
FILES=()

usage() {
    echo "Usage: $0 --top <module> [--liberty <path.lib>] [--prefix sg13cmos5l_] [--params \"-G P=0\"] [--work dir] --files <f1> [f2 ...]"
    exit 1
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --top)     TOP="$2"; shift 2 ;;
        --liberty) LIB="$2"; shift 2 ;;
        --prefix)  PREFIX="$2"; shift 2 ;;
        --params)  PARAMS="$2"; shift 2 ;;
        --work)    WORK_DIR="$2"; shift 2 ;;
        --files)   shift; while [[ $# -gt 0 && "$1" != --* ]]; do FILES+=("$1"); shift; done ;;
        *)         echo "Unknown option: $1"; usage ;;
    esac
done

[[ -z "$TOP" || ${#FILES[@]} -eq 0 ]] && usage
[[ -f "$LIB" ]] || { echo "Liberty file not found: $LIB"; exit 1; }
[[ -z "$WORK_DIR" ]] && WORK_DIR="$KIT_ROOT/build/lec_${TOP}"
mkdir -p "$WORK_DIR"

if ! command -v yosys >/dev/null 2>&1; then
    set +u
    [[ -f "$HOME/custom_functions/custom_functions.sh" ]] && source "$HOME/custom_functions/custom_functions.sh"
    command -v pyenv >/dev/null 2>&1 && pyenv Yosys >/dev/null 2>&1 || true
    set -u
fi

PRE_ABC_IL="$WORK_DIR/${TOP}_pre_abc.il"
GLS_OUT="$WORK_DIR/${TOP}_gls.v"
CELL_V="$WORK_DIR/lec_cells.v"
PPA_TXT="$WORK_DIR/${TOP}_ppa.txt"

echo "=== [buskit_verif][LEC 1/3] 0-Latch / 0-Loop Audit & Standard-Cell Synthesis ($TOP) ==="
yosys -m slang -q -p "
    read_slang --top $TOP $PARAMS ${FILES[*]};
    prep -top $TOP -flatten;
    scc -expect 0;
    select -assert-none t:\$dlatch t:\$adlatch t:\$dlatchsr;
"
yosys -m slang -q -p "
    read_slang --top $TOP $PARAMS ${FILES[*]};
    synth -nofsm -top $TOP;
    dfflibmap -liberty $LIB;
    write_rtlil $PRE_ABC_IL;
    abc -liberty $LIB;
    clean;
    write_verilog -noattr $GLS_OUT;
    tee -o $PPA_TXT stat -liberty $LIB;
"
grep -E "Number of cells:|dfrbp|Chip area for module" "$PPA_TXT" || true

echo "=== [buskit_verif][LEC 2/3] Extracting Exact Liberty Cell Equations ==="
python3 "$KIT_ROOT/formal/lec_liberty_extract.py" \
    --liberty "$LIB" --netlist "$GLS_OUT" --out "$CELL_V" --prefix "$PREFIX"

echo "=== [buskit_verif][LEC 3/3] Running 2-Stage Unbounded RTL-to-Gate Equivalence ==="
yosys -m slang -q -l "$WORK_DIR/lec_run.log" -p "
    read_slang --top $TOP $PARAMS ${FILES[*]};
    prep -top $TOP -flatten;
    async2sync;
    rename $TOP rtl_gold;
    design -stash des_rtl;

    read_rtlil $PRE_ABC_IL;
    read_verilog $CELL_V;
    hierarchy -top $TOP; flatten; proc; async2sync;
    rename $TOP mid_gate; design -stash des_mid;

    design -copy-from des_rtl -as rtl_gold rtl_gold;
    design -copy-from des_mid -as mid_gate mid_gate;
    equiv_make rtl_gold mid_gate equiv_s1;
    prep -top equiv_s1;
    equiv_simple;
    equiv_induct -seq 4;
    equiv_status -assert;

    design -reset;
    read_rtlil $PRE_ABC_IL;
    read_verilog $CELL_V;
    hierarchy -top $TOP; flatten; proc; async2sync;
    expose -evert-dff t:\$sdff; delete t:\$sdff;
    rename $TOP s2_gold; design -stash des_s2_gold;

    design -reset;
    read_verilog $GLS_OUT;
    read_verilog $CELL_V;
    hierarchy -top $TOP; flatten; proc; async2sync;
    expose -evert-dff t:\$sdff; delete t:\$sdff;
    rename $TOP s2_gate;

    design -copy-from des_s2_gold -as s2_gold s2_gold;
    miter -equiv -flatten -make_assert s2_gold s2_gate miter_s2;
    sat -verify -prove-asserts miter_s2;
"
grep -E "Equivalence successfully proven|SAT proof finished" "$WORK_DIR/lec_run.log"
echo "[PASS] Unbounded 2-Stage RTL-to-Gate LEC PROVEN: $TOP"
