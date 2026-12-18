#!/usr/bin/env bash
# Portable ASIC Static Sign-Off & Structural Netlist Purity Runner (Yosys/Slang + Verilator + ihp-sg13cmos5l)
#   Stage 1: Static RTL ASIC purity audit (FPGA reg initializers, unguarded initial blocks,
#            FPGA-only RAM/SRL synthesis attributes, and unused/silently-dropped parameters)
#   Stage 2: Yosys-Slang elaboration, multi-driver check, 0-latch/0-loop gate, and Verilator
#            structural lint (ASCRANGE, MULTIDRIVEN, UNOPTFLAT, LATCH, COMBDLY, PROCASSINIT)
#            across optional --sweep parameter corners
#   Stage 3: ihp-sg13cmos5l structural gate-netlist purity check (0 $print/initial/$write leaks)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

PDK_ROOT="${PDK_ROOT:-$HOME/.ciel/ihp-sg13/ihp-sg13cmos5l}"
LIB="${LIB:-$PDK_ROOT/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib}"
TOP=""
PARAMS=""
SWEEPS=()
INCDIRS=()
DEFINES=()
WORK_DIR=""
NO_SYNTH=0
NO_VERILATOR=0
SCAN_ONLY=0
STRICT_WARNINGS=0
FILES=()

usage() {
    echo "Usage: $0 [--top <module>] [--params \"-G P=V\"] [--sweep \"-G P=V\" ...] [-I|--incdir <dir> ...] [-D|--define <M> ...] [-f|--filelist <file.f> ...] [--liberty <path.lib>] [--work dir] [--no-synth] [--no-verilator] [--scan-only] [--strict-warnings] --files <f1> [f2 ...]"
    exit 1
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --top)             TOP="$2"; shift 2 ;;
        --params)          PARAMS="$2"; shift 2 ;;
        --sweep)           SWEEPS+=("$2"); shift 2 ;;
        -I|--incdir)       INCDIRS+=("$2"); shift 2 ;;
        -D|--define)       DEFINES+=("$2"); shift 2 ;;
        -f|--filelist)
            FL_PATH="$2"
            [[ -f "$FL_PATH" ]] || { echo "Error: filelist not found: $FL_PATH"; exit 1; }
            while IFS= read -r fl_line || [[ -n "$fl_line" ]]; do
                fl_line="${fl_line%$'\r'}"
                fl_trim="$(echo "$fl_line" | sed 's/^[[:space:]]*//;s/[[:space:]]*$//')"
                [[ -z "$fl_trim" || "$fl_trim" == \#* || "$fl_trim" == //* ]] && continue
                FILES+=("$fl_trim")
            done < "$FL_PATH"
            shift 2 ;;
        --liberty)         LIB="$2"; shift 2 ;;
        --work)            WORK_DIR="$2"; shift 2 ;;
        --no-synth)        NO_SYNTH=1; shift ;;
        --no-verilator)    NO_VERILATOR=1; shift ;;
        --scan-only)       SCAN_ONLY=1; shift ;;
        --strict-warnings) STRICT_WARNINGS=1; shift ;;
        --files)           shift; while [[ $# -gt 0 && "$1" != --* && "$1" != -* ]]; do FILES+=("$1"); shift; done ;;
        -h|--help)         usage ;;
        *)                 echo "Unknown option: $1"; usage ;;
    esac
done

[[ ${#FILES[@]} -eq 0 ]] && usage
if [[ "$SCAN_ONLY" -eq 0 && -z "$TOP" ]]; then
    echo "Error: --top <module> is required unless --scan-only is specified."
    usage
fi

if [[ -z "$WORK_DIR" ]]; then
    if [[ -n "$TOP" ]]; then
        WORK_DIR="$KIT_ROOT/build/asic_lint_${TOP}"
    else
        WORK_DIR="$KIT_ROOT/build/asic_lint_scan"
    fi
fi
mkdir -p "$WORK_DIR"

FAILURES=0

echo "=== [buskit_verif][ASIC-LINT 1/3] Static RTL Purity & Unused-Parameter Audit ==="
set +e
python3 - "$TOP" "${FILES[@]}" <<'PYEOF'
import os
import re
import sys

top_mod = sys.argv[1]
files = sys.argv[2:]

SIM_ONLY_IFDEF = {"SIMULATION", "SIM", "FORMAL", "__ICARUS__", "VERILATOR", "COCOTB_SIM"}
FPGA_ATTR_RE = re.compile(
    r"\b(ram_style|ramstyle|rom_style|srl_style|shreg_extract|use_dsp|extract_enable|extract_reset)\b",
    re.IGNORECASE,
)
REG_INIT_RE = re.compile(
    r"^\s*(?:output\s+)?(?:reg|logic)\s+(?:signed\s+)?(?:\[[^\]]*\]\s*)*[A-Za-z_]\w*(?:\s*\[[^\]]*\])*\s*="
)
INITIAL_RE = re.compile(r"\binitial\b")
TRANSLATE_OFF_RE = re.compile(
    r"(?://|/\*)\s*(?:pragma|synopsys|synthesis)\s+translate_off\b",
    re.IGNORECASE,
)
TRANSLATE_ON_RE = re.compile(
    r"(?://|/\*)\s*(?:pragma|synopsys|synthesis)\s+translate_on\b",
    re.IGNORECASE,
)


def blank_translate_off_regions(raw_text):
    # Remove synthesis translate_off regions before stripping comments so pragma guards stay intact
    out = []
    in_off = False
    for line in raw_text.splitlines():
        if TRANSLATE_OFF_RE.search(line):
            in_off = True
            out.append("")
            continue
        if TRANSLATE_ON_RE.search(line):
            in_off = False
            out.append("")
            continue
        out.append("" if in_off else line)
    return "\n".join(out) + ("\n" if raw_text.endswith("\n") else "")


def strip_comments_preserve_lines(text):
    out = []
    i = 0
    n = len(text)
    in_block = False
    in_line = False
    in_str = False
    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if in_line:
            if ch == "\n":
                in_line = False
                out.append("\n")
            else:
                out.append(" ")
            i += 1
        elif in_block:
            if ch == "*" and nxt == "/":
                in_block = False
                out.append("  ")
                i += 2
            elif ch == "\n":
                out.append("\n")
                i += 1
            else:
                out.append(" ")
                i += 1
        elif in_str:
            if ch == "\\" and nxt:
                out.append("  ")
                i += 2
            elif ch == '"':
                in_str = False
                out.append('"')
                i += 1
            elif ch == "\n":
                in_str = False
                out.append("\n")
                i += 1
            else:
                out.append(" ")
                i += 1
        else:
            if ch == "/" and nxt == "/":
                in_line = True
                out.append("  ")
                i += 2
            elif ch == "/" and nxt == "*":
                in_block = True
                out.append("  ")
                i += 2
            elif ch == '"':
                in_str = True
                out.append('"')
                i += 1
            else:
                out.append(ch)
                i += 1
    return "".join(out)


def is_sim_only_macro(macro):
    return (macro in SIM_ONLY_IFDEF) or macro.startswith("SIM_")


def filter_synth_lines(clean_text):
    # Track synthesis-off conditional compilation branches (`ifndef SYNTHESIS, `ifdef FORMAL, etc.)
    stack = []
    synth_lines = []
    for lineno, line in enumerate(clean_text.splitlines(), 1):
        s = line.strip()
        m_ifdef = re.match(r"^`ifdef\s+([A-Za-z_]\w*)", s)
        m_ifndef = re.match(r"^`ifndef\s+([A-Za-z_]\w*)", s)
        m_elsif = re.match(r"^`elsif\s+([A-Za-z_]\w*)", s)
        m_else = re.match(r"^`else\b", s)
        m_endif = re.match(r"^`endif\b", s)

        if m_ifdef:
            macro = m_ifdef.group(1)
            if is_sim_only_macro(macro):
                stack.append(("sim", True))
            elif macro == "SYNTHESIS":
                stack.append(("synth", False))
            else:
                stack.append(("other", False))
            synth_lines.append((lineno, ""))
            continue
        if m_ifndef:
            macro = m_ifndef.group(1)
            if macro == "SYNTHESIS":
                stack.append(("sim", True))
            elif is_sim_only_macro(macro):
                stack.append(("synth", False))
            else:
                stack.append(("other", False))
            synth_lines.append((lineno, ""))
            continue
        if m_elsif:
            macro = m_elsif.group(1)
            if stack:
                kind, _ = stack.pop()
                if is_sim_only_macro(macro):
                    stack.append(("sim", True))
                elif macro == "SYNTHESIS":
                    stack.append(("synth", False))
                else:
                    stack.append((kind, False))
            synth_lines.append((lineno, ""))
            continue
        if m_else:
            if stack:
                kind, off = stack.pop()
                if kind == "sim":
                    stack.append(("sim_else", False))
                elif kind == "synth":
                    stack.append(("synth_else", True))
                else:
                    stack.append((kind, off))
            synth_lines.append((lineno, ""))
            continue
        if m_endif:
            if stack:
                stack.pop()
            synth_lines.append((lineno, ""))
            continue

        is_off = any(off for _, off in stack)
        synth_lines.append((lineno, "" if is_off else line))
    return synth_lines


def extract_balanced_parens(text, open_idx):
    depth = 0
    for idx in range(open_idx, len(text)):
        if text[idx] == "(":
            depth += 1
        elif text[idx] == ")":
            depth -= 1
            if depth == 0:
                return text[open_idx + 1 : idx], idx
    return "", -1


def parse_param_names(param_blob):
    # Split top-level comma-separated parameter declarations (ignoring commas inside (), {}, [])
    items = []
    cur = []
    dp = db = dk = 0
    for ch in param_blob:
        if ch == "(":
            dp += 1
        elif ch == ")":
            dp -= 1
        elif ch == "{":
            db += 1
        elif ch == "}":
            db -= 1
        elif ch == "[":
            dk += 1
        elif ch == "]":
            dk -= 1
        elif ch == "," and dp == 0 and db == 0 and dk == 0:
            items.append("".join(cur))
            cur = []
            continue
        cur.append(ch)
    if cur:
        items.append("".join(cur))

    names = []
    in_localparam = False
    for item in items:
        s = item.strip()
        if not s:
            continue
        if re.match(r"^localparam\b", s):
            in_localparam = True
            continue
        if re.match(r"^parameter\b", s):
            in_localparam = False
        if in_localparam:
            continue
        lhs = s.split("=", 1)[0]
        # Strip trailing unpacked dimensions if any
        lhs = re.sub(r"\[[^\]]*\]\s*$", "", lhs).strip()
        m = re.search(r"([A-Za-z_]\w*)\s*$", lhs)
        if m:
            names.append(m.group(1))
    return names


def audit_unused_params(clean_text, path, target_top):
    issues = []
    for m in re.finditer(r"\bmodule\s+([A-Za-z_]\w*)\b", clean_text):
        mod_name = m.group(1)
        if target_top and mod_name != target_top:
            continue
        end_m = re.search(r"\bendmodule\b", clean_text[m.end() :])
        if not end_m:
            continue
        mod_text = clean_text[m.start() : m.end() + end_m.end()]
        # Check optional SystemVerilog package import clauses and #( ... ) parameter list
        after_name = mod_text[len(m.group(0)) :]
        hdr_m = re.match(
            r"(?:\s+import\s+[A-Za-z_]\w*::(?:\*|[A-Za-z_]\w*)\s*;)*\s*#\s*\(",
            after_name,
        )
        param_names = []
        if hdr_m:
            open_pos = len(m.group(0)) + hdr_m.end() - 1
            blob, _ = extract_balanced_parens(mod_text, open_pos)
            param_names.extend(parse_param_names(blob))
        else:
            # Verilog-1995/2001 body parameter declarations
            for pm in re.finditer(r"^\s*parameter\b([^;]+);", mod_text, re.MULTILINE):
                param_names.extend(parse_param_names("parameter " + pm.group(1)))

        for pname in param_names:
            hits = re.findall(r"\b" + re.escape(pname) + r"\b", mod_text)
            if len(hits) <= 1:
                issues.append((path, mod_name, pname))
    return issues


total_reg_inits = 0
total_unguarded_init = 0
total_fpga_attrs = 0
total_unused_params = 0

for path in files:
    if not os.path.isfile(path):
        print(f"[FAIL] File not found: {path}")
        sys.exit(2)
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        raw = f.read()

    clean = strip_comments_preserve_lines(raw)
    synth_clean = strip_comments_preserve_lines(blank_translate_off_regions(raw))
    synth_lines = filter_synth_lines(synth_clean)
    bname = os.path.basename(path)

    file_reg_inits = []
    file_inits = []
    file_attrs = []
    in_func_or_task = False

    for lineno, line in synth_lines:
        s = line.strip()
        if not s:
            continue
        if re.match(r"^(?:function|task)\b", s):
            in_func_or_task = True
        if re.match(r"^(?:endfunction|endtask)\b", s):
            in_func_or_task = False
            continue
        if not in_func_or_task:
            if REG_INIT_RE.match(line):
                file_reg_inits.append(lineno)
            if INITIAL_RE.search(line):
                file_inits.append(lineno)
        for attr_m in re.finditer(r"\(\*(.*?)\*\)", line):
            if FPGA_ATTR_RE.search(attr_m.group(1)):
                file_attrs.append((lineno, attr_m.group(1).strip()))

    if file_reg_inits:
        total_reg_inits += len(file_reg_inits)
        sample = ", ".join(str(x) for x in file_reg_inits[:6])
        more = f" (+{len(file_reg_inits) - 6} more)" if len(file_reg_inits) > 6 else ""
        print(f"[FAIL][ASIC-REG-INIT] {bname}: {len(file_reg_inits)} FPGA reg initializer(s) at line(s) {sample}{more}")

    if file_inits:
        total_unguarded_init += len(file_inits)
        sample = ", ".join(str(x) for x in file_inits[:6])
        print(f"[FAIL][ASIC-INITIAL]  {bname}: {len(file_inits)} unguarded initial block(s) at line(s) {sample}")

    if file_attrs:
        total_fpga_attrs += len(file_attrs)
        sample = ", ".join(f"L{ln}({txt})" for ln, txt in file_attrs[:4])
        more = f" (+{len(file_attrs) - 4} more)" if len(file_attrs) > 4 else ""
        print(f"[FAIL][ASIC-FPGA-ATTR] {bname}: {len(file_attrs)} FPGA synthesis attribute(s): {sample}{more}")

    unused = audit_unused_params(clean, bname, top_mod)
    for fname, mod_name, pname in unused:
        total_unused_params += 1
        print(f"[FAIL][UNUSED-PARAM]  {fname} ({mod_name}): declared parameter '{pname}' is never used in module body")

print(
    f"[INFO][ASIC-LINT 1/3] Summary across {len(files)} file(s): "
    f"reg_inits={total_reg_inits}, unguarded_initial={total_unguarded_init}, "
    f"fpga_attrs={total_fpga_attrs}, unused_params={total_unused_params}"
)
if total_reg_inits or total_unguarded_init or total_fpga_attrs or total_unused_params:
    sys.exit(1)
PYEOF
STATIC_RC=$?
set -e
if [[ "$STATIC_RC" -ne 0 ]]; then
    FAILURES=$((FAILURES + 1))
else
    echo "[PASS][ASIC-LINT 1/3] Static RTL purity & parameter usage clean"
fi

if [[ "$SCAN_ONLY" -eq 1 ]]; then
    if [[ "$FAILURES" -eq 0 ]]; then
        echo "[PASS] ASIC static scan complete (0 violations)"
        exit 0
    else
        echo "[FAIL] ASIC static scan found violations"
        exit 1
    fi
fi

if ! command -v yosys >/dev/null 2>&1; then
    set +u
    [[ -f "$HOME/custom_functions/custom_functions.sh" ]] && source "$HOME/custom_functions/custom_functions.sh"
    command -v pyenv >/dev/null 2>&1 && pyenv Yosys >/dev/null 2>&1 || true
    set -u
fi

if [[ ${#SWEEPS[@]} -eq 0 ]]; then
    SWEEPS=("$PARAMS")
fi

SLANG_EXTRA=()
VERIL_EXTRA=()
for inc in "${INCDIRS[@]}"; do
    SLANG_EXTRA+=("-I" "$inc")
    VERIL_EXTRA+=("-I$inc")
done
for def in "${DEFINES[@]}"; do
    SLANG_EXTRA+=("-D" "$def")
    VERIL_EXTRA+=("-D$def")
done

echo "=== [buskit_verif][ASIC-LINT 2/3] Yosys-Slang + Check + Verilator Structural Lint ($TOP, ${#SWEEPS[@]} corner(s)) ==="
STAGE2_FAIL=0
CORNER_IDX=0

for CUR_PARAMS in "${SWEEPS[@]}"; do
    CORNER_IDX=$((CORNER_IDX + 1))
    SLANG_LOG="$WORK_DIR/${TOP}_slang_lint_c${CORNER_IDX}.log"
    VERIL_LOG="$WORK_DIR/${TOP}_verilator_lint_c${CORNER_IDX}.log"
    CORNER_LABEL="${CUR_PARAMS:-default}"

    set +e
    yosys -m slang -p "
        read_slang --top $TOP -D SYNTHESIS ${SLANG_EXTRA[*]} $CUR_PARAMS ${FILES[*]};
        proc;
        check;
        prep -top $TOP -flatten;
        select -assert-none t:\$dlatch t:\$adlatch t:\$dlatchsr;
        opt;
        techmap;
        opt;
        scc -expect 0;
    " >"$SLANG_LOG" 2>&1
    YOSYS_LINT_RC=$?
    set -e

    if [[ "$YOSYS_LINT_RC" -ne 0 ]]; then
        echo "[FAIL][ASIC-LINT 2/3][corner #$CORNER_IDX: $CORNER_LABEL] Yosys-Slang elaboration / 0-latch / 0-loop gate FAILED (see $SLANG_LOG)"
        grep -iE "error:|assert|scc|dlatch|multiple conflicting drivers" "$SLANG_LOG" | head -n 20 || true
        STAGE2_FAIL=1
    else
        MULTI_DRV=$(grep -cE "multiple conflicting drivers" "$SLANG_LOG" || true)
        SLANG_WARNS=$(grep -cE ": warning:" "$SLANG_LOG" || true)
        HAZARD_WARNS=$(grep -cE ": warning:.*(shift-count-overflow|shift count|\[-1:0\]|reversed|negative)" "$SLANG_LOG" || true)
        if [[ "$MULTI_DRV" -gt 0 ]]; then
            echo "[FAIL][ASIC-LINT 2/3][corner #$CORNER_IDX: $CORNER_LABEL] Yosys check detected $MULTI_DRV multiple-conflicting-driver signal(s):"
            grep -E "multiple conflicting drivers" "$SLANG_LOG" | head -n 15 || true
            STAGE2_FAIL=1
        elif [[ "$HAZARD_WARNS" -gt 0 ]]; then
            echo "[FAIL][ASIC-LINT 2/3][corner #$CORNER_IDX: $CORNER_LABEL] Slang reported $HAZARD_WARNS hazardous elaboration warning(s):"
            grep -E ": warning:.*(shift-count-overflow|shift count|\[-1:0\]|reversed|negative)" "$SLANG_LOG" | head -n 15 || true
            STAGE2_FAIL=1
        elif [[ "$STRICT_WARNINGS" -eq 1 && "$SLANG_WARNS" -gt 0 ]]; then
            echo "[FAIL][ASIC-LINT 2/3][corner #$CORNER_IDX: $CORNER_LABEL] --strict-warnings active and Slang reported $SLANG_WARNS warning(s):"
            grep -E ": warning:" "$SLANG_LOG" | head -n 15 || true
            STAGE2_FAIL=1
        else
            echo "[PASS][ASIC-LINT 2/3][corner #$CORNER_IDX: $CORNER_LABEL] Yosys-Slang clean (0 multi-driver, 0 latches, 0 loops, slang_warns=$SLANG_WARNS)"
        fi
    fi

    if [[ "$NO_VERILATOR" -eq 0 ]] && command -v verilator >/dev/null 2>&1; then
        # Translate "-G P=V" into Verilator "-GP=V"
        VERIL_PARAMS=()
        if [[ -n "$CUR_PARAMS" ]]; then
            read -r -a RAW_P <<< "$CUR_PARAMS"
            i=0
            while [[ $i -lt ${#RAW_P[@]} ]]; do
                if [[ "${RAW_P[$i]}" == "-G" && $((i + 1)) -lt ${#RAW_P[@]} ]]; then
                    VERIL_PARAMS+=("-G${RAW_P[$((i + 1))]}")
                    i=$((i + 2))
                else
                    VERIL_PARAMS+=("${RAW_P[$i]}")
                    i=$((i + 1))
                fi
            done
        fi

        set +e
        verilator --lint-only -Wall -Wno-fatal -DSYNTHESIS \
            -Wno-DECLFILENAME -Wno-UNUSED -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
            -Wno-PINCONNECTEMPTY -Wno-SYNCASYNCNET -Wno-EOFNEWLINE -Wno-TIMESCALEMOD \
            "${VERIL_EXTRA[@]}" "${VERIL_PARAMS[@]}" --top-module "$TOP" "${FILES[@]}" >"$VERIL_LOG" 2>&1
        VERIL_RC=$?
        set -e

        VERIL_HAZARDS=$(grep -cE "%(Error|Warning)-(ASCRANGE|MULTIDRIVEN|UNOPTFLAT|LATCH|COMBDLY|PROCASSINIT|REDEFMACRO|PINMISSING):" "$VERIL_LOG" || true)
        VERIL_ERRORS=$(grep -cE "^%Error" "$VERIL_LOG" || true)
        VERIL_WARNS=$(grep -cE "^%Warning-" "$VERIL_LOG" || true)

        if [[ "$VERIL_RC" -ne 0 || "$VERIL_ERRORS" -gt 0 || "$VERIL_HAZARDS" -gt 0 ]]; then
            echo "[FAIL][ASIC-LINT 2/3][Verilator][corner #$CORNER_IDX: $CORNER_LABEL] errors=$VERIL_ERRORS hazardous_warnings=$VERIL_HAZARDS (see $VERIL_LOG):"
            grep -E "^%Error|%(Error|Warning)-(ASCRANGE|MULTIDRIVEN|UNOPTFLAT|LATCH|COMBDLY|PROCASSINIT|REDEFMACRO|PINMISSING):" "$VERIL_LOG" | head -n 15 || true
            STAGE2_FAIL=1
        elif [[ "$STRICT_WARNINGS" -eq 1 && "$VERIL_WARNS" -gt 0 ]]; then
            echo "[FAIL][ASIC-LINT 2/3][Verilator][corner #$CORNER_IDX: $CORNER_LABEL] --strict-warnings active and Verilator reported $VERIL_WARNS warning(s):"
            grep -E "^%Warning-" "$VERIL_LOG" | head -n 15 || true
            STAGE2_FAIL=1
        else
            echo "[PASS][ASIC-LINT 2/3][Verilator][corner #$CORNER_IDX: $CORNER_LABEL] 0 errors, 0 hazardous warnings (ASCRANGE/MULTIDRIVEN/UNOPTFLAT/LATCH/COMBDLY; total_warns=$VERIL_WARNS)"
        fi
    fi
done

if [[ "$STAGE2_FAIL" -ne 0 ]]; then
    FAILURES=$((FAILURES + 1))
fi

if [[ "$NO_SYNTH" -eq 0 ]]; then
    [[ -f "$LIB" ]] || { echo "[FAIL] Liberty file not found: $LIB"; exit 1; }
    GLS_OUT="$WORK_DIR/${TOP}_asic_gls.v"
    SYNTH_LOG="$WORK_DIR/${TOP}_asic_synth.log"
    PPA_TXT="$WORK_DIR/${TOP}_asic_ppa.txt"

    SYNTH_PARAMS="${PARAMS:-${SWEEPS[0]}}"
    echo "=== [buskit_verif][ASIC-LINT 3/3] ihp-sg13cmos5l Structural Gate-Netlist Purity ($TOP) ==="
    set +e
    yosys -m slang -q -l "$SYNTH_LOG" -p "
        read_slang --top $TOP -D SYNTHESIS ${SLANG_EXTRA[*]} $SYNTH_PARAMS ${FILES[*]};
        synth -nofsm -top $TOP;
        dfflibmap -liberty $LIB;
        abc -liberty $LIB;
        clean;
        write_verilog -noattr $GLS_OUT;
        tee -o $PPA_TXT stat -liberty $LIB;
    "
    SYNTH_RC=$?
    set -e

    if [[ "$SYNTH_RC" -ne 0 ]]; then
        echo "[FAIL][ASIC-LINT 3/3] Synthesis failed (see $SYNTH_LOG)"
        FAILURES=$((FAILURES + 1))
    else
        PRINT_CELLS=$(awk '$NF == "$print" {sum += $1} END {print sum+0}' "$PPA_TXT")
        UNMAPPED_SIM=$(awk '$NF ~ /^\$(print|check|assert|assume|dlatch|adlatch|dlatchsr|dff|sdff|adff)$/ {sum += $1} END {print sum+0}' "$PPA_TXT")
        LEAKED_STMTS=$(grep -cE '\binitial\b|\$write\b|\$display\b|\$finish\b|\$error\b|\$fatal\b|\$stop\b' "$GLS_OUT" || true)

        grep -E "cells$|dfrbp|Chip area for module|\\\$print" "$PPA_TXT" || true

        if [[ "$PRINT_CELLS" -gt 0 || "$UNMAPPED_SIM" -gt 0 || "$LEAKED_STMTS" -gt 0 ]]; then
            echo "[FAIL][ASIC-NETLIST-LEAK] Structural gate netlist $GLS_OUT is NOT ASIC-clean: \$print_cells=$PRINT_CELLS, unmapped_sim_cells=$UNMAPPED_SIM, procedural_sim_lines=$LEAKED_STMTS"
            grep -nE '\binitial\b|\$write\b|\$display\b|\$finish\b|\$error\b|\$fatal\b|\$stop\b' "$GLS_OUT" | head -n 10 || true
            FAILURES=$((FAILURES + 1))
        else
            echo "[PASS][ASIC-LINT 3/3] Structural gate netlist clean (0 \$print cells, 0 leaked initial/\$write statements)"
        fi
    fi
fi

if [[ "$FAILURES" -eq 0 ]]; then
    echo "[PASS] ASIC sign-off lint PASSED: $TOP"
    exit 0
else
    echo "[FAIL] ASIC sign-off lint FAILED ($FAILURES stage(s) failed): $TOP"
    exit 1
fi
