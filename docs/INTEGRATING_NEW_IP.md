# Integrating New IP into CrocoScale_BusKit

This cookbook walks through adding a new bus component — such as an AXI4 register slice, Wishbone B4 interconnect, AXI4-Lite CDC bridge, or passive bus analyzer — to **CrocoScale_BusKit** and bringing it to full sign-off.

---

## 1. Place RTL, Constraints, and Filelists

1. Create the component folder under the appropriate protocol subtree in `rtl/`:
   - Common primitive: `rtl/common/<category>/<module>.sv`
   - AXI4-Full IP: `rtl/axi4/<category>/<module>.sv` (e.g., `rtl/axi4/reg_slice/axi4_reg_slice.sv`)
   - AXI4-Lite IP: `rtl/axil/<category>/<module>.sv`
   - Wishbone B4 IP: `rtl/wb_b4/<category>/<module>.sv`
   - Wishbone B3-only IP (when incompatible with B4): `rtl/wb_b3/<category>/<module>.sv`
   - Cross-protocol bridge: `rtl/bridges/<src>_to_<dst>/<module>.sv`
2. If the IP crosses asynchronous clock domains, add a dedicated `ihp-sg13cmos5l` constraint file under `constraints/ihp130/<module>.sdc` with surgical Stage-0 synchronizer exceptions and point-to-point `set_max_delay` Gray skew bounds.
3. Create a standalone synthesis filelist `filelists/<module>.f` (paths relative to the `CrocoScale_BusKit/` root, Unix `LF` endings, bottom-up dependency order) and add the new RTL file(s) to `filelists/buskit_all.f`.

---

## 2. Create a Simulation Testbench from the Starter Templates

Clone the closest template from `verif/templates/` into `verif/tests/<protocol>/tb_<module>.sv`:

- **AXI4-Full single-clock IP:** `verif/templates/tb_axi4_dut_template.sv`
- **AXI4-Lite single-clock IP:** `verif/templates/tb_axil_dut_template.sv`
- **Dual-clock CDC / RDC IP:** `verif/templates/tb_axi4_cdc_template.sv`

Hook up your DUT inside the template:

- Keep `axi4_protocol_monitor` / `axil_protocol_monitor` / `wb_protocol_monitor` enabled on every trusted boundary (`enable_i = 1'b1`).
- Keep `xilinx_pc_axi4` / `xilinx_pc_axil` instantiated on AXI ports and keep reset asserted for at least `20` clock cycles.
- Set `DUT_DECOUPLES_AW_W = 1'b1` if your DUT buffers `AW` independently of `W` so all `25/25` `(5 × 5)` handshake matrix pairs execute automatically.
- Test with both Vivado `xsim` (including 160-rule Xilinx PC and coverage) and Icarus Verilog (`-g2012`):

```powershell
.\verif\runners\run_xsim.ps1 -Top tb_<module> `
    -Filelist .\filelists\<module>.f `
    -Files .\verif\tests\<protocol>\tb_<module>.sv `
    -UseXilinxPC -Coverage -Seeds @("C0C05CA1","51C0DE99")
```

```bash
bash verif/runners/run_iverilog.sh --top tb_<module> \
    --files rtl/<path>/<module>.sv verif/tests/<protocol>/tb_<module>.sv
```

---

## 3. Add a Formal Proof Harness

Create `verif/tests/<protocol>/formal_<module>.sv` using the drop-in property checkers in `verif/formal/`:

- Instantiate `f_axi4_props` or `f_axil_props` with `ASSUME_MASTER=1, ASSUME_SLAVE=0` on subordinate ports and `ASSUME_MASTER=0, ASSUME_SLAVE=1` on manager ports.
- Include explicit `cover()` witnesses for key operating scenarios (write, read, backpressure, error/abort paths) to rule out vacuous passes.
- For dual-clock CDC modules, instantiate `f_cdc_gray_checker` and `f_cdc_round_counter` from `verif/formal/f_cdc_props.sv` and run with `--multiclock`.

Run BMC, cover reachability, and unbounded k-induction:

```bash
# Single-clock IP
bash verif/runners/run_formal.sh --top formal_<module> --mode all --depth 14 \
    --files rtl/<path>/<module>.sv verif/tests/<protocol>/formal_<module>.sv

# Dual-clock CDC IP
bash verif/runners/run_formal.sh --top formal_<module> --multiclock --mode bmc --depth 14 \
    --files rtl/<path>/<module>.sv verif/tests/<protocol>/formal_<module>.sv
```

---

## 4. Sign Off 0-Latch / 0-Loop Lint & 2-Stage `ihp-sg13cmos5l` Gate LEC

Verify zero latches, zero combinational loops, `ihp-sg13cmos5l` cell area/FF count, and mathematical RTL-to-Gate equivalence:

```bash
bash verif/runners/run_lec_gate.sh --top <module> \
    --files rtl/<path>/<module>.sv
```

*(Pass `--params "-G PARAM=VAL"` to sweep key architectural parameter configurations such as `MAX_OUTSTANDING` or directional modes.)*

---

## 5. Register in Unified Regressions & Update Docs

1. Add the new `xsim` suite entry to `verif/run_all.ps1`.
2. Add the Icarus simulation, formal proof, and Gate LEC invocations to `verif/run_all.sh`.
3. Add the new IP row and its measured `ihp-sg13cmos5l` flip-flop count and cell area to the catalog and PPA table in `README.md`.
4. Confirm zero hardcoded host paths exist anywhere in your files before opening a PR.
