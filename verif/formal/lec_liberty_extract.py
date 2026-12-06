#!/usr/bin/env python3
"""
PDK-Agnostic Liberty Standard-Cell Boolean & Flip-Flop Extractor for Yosys LEC.

Parses a Liberty (.lib) file and emits pure synthesizable behavioral Verilog
models for every standard cell instantiated in a mapped gate-level netlist.
Tested against IHP 130nm CMOS5L (ihp-sg13cmos5l) standard cells.
"""

import argparse
import re
import sys


def lib_expr_to_verilog(expr: str) -> str:
    s = expr.strip()
    while "'" in s:
        s = re.sub(r"(\b[A-Za-z0-9_]+\b)'", r"(~\1)", s)
        s = re.sub(r"(\([^()]+\))'", r"(~\1)", s)
    s = s.replace("!", "~").replace("*", "&").replace("+", "|")
    prev = None
    while prev != s:
        prev = s
        s = re.sub(r"([A-Za-z0-9_\)])\s+([A-Za-z0-9_\(~])", r"\1 & \2", s)
    return s


def extract_cells(lib_path: str, gls_path: str, out_path: str, prefix: str) -> int:
    lib_txt = open(lib_path, encoding="utf-8", errors="ignore").read()
    gls_txt = open(gls_path, encoding="utf-8", errors="ignore").read()

    if prefix:
        used_cells = sorted(set(re.findall(rf"\b({re.escape(prefix)}[a-zA-Z0-9_]+)\b", gls_txt)))
    else:
        # Collect all instantiated cell types from the gate-level netlist
        used_cells = sorted(set(re.findall(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s+[A-Za-z_\\]", gls_txt, re.M)))
        kw = {"module", "endmodule", "input", "output", "inout", "wire", "reg", "assign", "parameter", "localparam"}
        used_cells = [c for c in used_cells if c not in kw]

    cells_body = {}
    for m in re.finditer(r'\bcell\s*\(\s*"?([A-Za-z0-9_]+)"?\s*\)\s*\{', lib_txt):
        cname = m.group(1)
        if cname not in used_cells:
            continue
        i = m.end()
        depth = 1
        while i < len(lib_txt) and depth > 0:
            if lib_txt[i] == "{":
                depth += 1
            elif lib_txt[i] == "}":
                depth -= 1
            i += 1
        cells_body[cname] = lib_txt[m.end() : i - 1]

    missing = [c for c in used_cells if c not in cells_body]
    if missing:
        raise RuntimeError(f"Cells referenced in netlist not found in Liberty file: {missing}")

    mods = []
    for cname in used_cells:
        body = cells_body[cname]
        inputs, outputs, out_funcs = [], [], {}

        for pm in re.finditer(r'\bpin\s*\(\s*"?([A-Za-z0-9_]+)"?\s*\)\s*\{', body):
            pname = pm.group(1)
            j = pm.end()
            d = 1
            while j < len(body) and d > 0:
                if body[j] == "{":
                    d += 1
                elif body[j] == "}":
                    d -= 1
                j += 1
            pbody = body[pm.end() : j - 1]
            dm = re.search(r'\bdirection\s*:\s*"?(input|output)"?\s*;', pbody)
            if not dm:
                continue
            if dm.group(1) == "input":
                inputs.append(pname)
            else:
                outputs.append(pname)
                fm = re.search(r'\bfunction\s*:\s*"([^"]+)"\s*;', pbody)
                if fm:
                    out_funcs[pname] = fm.group(1)

        ffm = re.search(
            r'\bff\s*\(\s*"?([A-Za-z0-9_]+)"?\s*,\s*"?([A-Za-z0-9_]+)"?\s*\)\s*\{([^}]*)\}',
            body,
            re.S,
        )
        lines = [f"module {cname} (" + ", ".join(inputs + outputs) + ");"]
        for p in inputs:
            lines.append(f"  input {p};")
        for p in outputs:
            lines.append(f"  output {p};")

        if ffm:
            iq, iqn, ffbody = ffm.group(1), ffm.group(2), ffm.group(3)
            clk_expr = re.search(r'clocked_on\s*:\s*"([^"]+)"', ffbody).group(1).strip()
            clk_edge = "negedge" if clk_expr.startswith("!") else "posedge"
            clk_sig = clk_expr.lstrip("!").strip()
            ns_expr = lib_expr_to_verilog(re.search(r'next_state\s*:\s*"([^"]+)"', ffbody).group(1))
            clr_m = re.search(r'clear\s*:\s*"([^"]+)"', ffbody)
            pre_m = re.search(r'preset\s*:\s*"([^"]+)"', ffbody)

            lines.append(f"  reg {iq};")
            lines.append(f"  wire {iqn} = ~{iq};")
            sens = [f"{clk_edge} {clk_sig}"]
            conds = []
            if clr_m:
                ce = clr_m.group(1).strip()
                cs = ce.lstrip("!").strip()
                sens.append(("negedge " if ce.startswith("!") else "posedge ") + cs)
                conds.append((f"!{cs}" if ce.startswith("!") else cs, "1'b0"))
            if pre_m:
                pe = pre_m.group(1).strip()
                ps = pe.lstrip("!").strip()
                sens.append(("negedge " if pe.startswith("!") else "posedge ") + ps)
                conds.append((f"!{ps}" if pe.startswith("!") else ps, "1'b1"))

            lines.append(f"  always @({' or '.join(sens)}) begin")
            if conds:
                for idx, (c, val) in enumerate(conds):
                    kw = "if" if idx == 0 else "else if"
                    lines.append(f"    {kw} ({c}) {iq} <= {val};")
                lines.append(f"    else {iq} <= {ns_expr};")
            else:
                lines.append(f"    {iq} <= {ns_expr};")
            lines.append("  end")

        for p in outputs:
            if p not in out_funcs:
                raise RuntimeError(f"Output pin {p} in cell {cname} has no Liberty function equation")
            lines.append(f"  assign {p} = {lib_expr_to_verilog(out_funcs[p])};")

        lines.append("endmodule\n")
        mods.append("\n".join(lines))

    with open(out_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(mods))
    return len(used_cells)


def main() -> int:
    ap = argparse.ArgumentParser(description="Extract behavioral Verilog models from Liberty for Yosys LEC")
    ap.add_argument("--liberty", required=True, help="Path to standard-cell Liberty (.lib) file")
    ap.add_argument("--netlist", required=True, help="Path to mapped gate-level Verilog netlist")
    ap.add_argument("--out", required=True, help="Output behavioral Verilog cell library path")
    ap.add_argument("--prefix", default="", help="Optional standard-cell name prefix filter (e.g. sg13cmos5l_)")
    args = ap.parse_args()

    n = extract_cells(args.liberty, args.netlist, args.out, args.prefix)
    print(f"[lec_liberty_extract] Extracted exact Liberty equations for {n} cell(s) -> {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
