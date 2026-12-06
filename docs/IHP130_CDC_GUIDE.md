# IHP 130nm (`ihp-sg13cmos5l`) CDC Tapeout Guide — `wb_b4_cdc` & `wbb4_cdc_top`

This guide documents the mandatory ASIC synthesis, timing-constraint, and Place & Route rules for integrating `wb_b4_cdc` and `wbb4_cdc_top` in LibreLane / OpenROAD / OpenSTA flows targeting **IHP 130nm CMOS5L (`ihp-sg13cmos5l`)**.

---

## 1. What to Include in ASIC Synthesis / LibreLane

- **RTL Sources (Full Wrapper):** Listed in dependency order in [`filelists/wbb4_cdc_top.f`](../filelists/wbb4_cdc_top.f) (`rtl/common/cdc/*.sv` + `rtl/wb_b4/cdc/*.sv`, 8 files total).
- **RTL Sources (Standalone Core Only):** Listed in [`filelists/wb_b4_cdc.f`](../filelists/wb_b4_cdc.f) (`rtl/common/cdc/*.sv` + `rtl/wb_b4/cdc/wb_b4_cdc.sv`, 6 files total).
- **Top-Level Module:** `wbb4_cdc_top` (in [`rtl/wb_b4/cdc/wbb4_cdc_top.sv`](../rtl/wb_b4/cdc/wbb4_cdc_top.sv)) or `wb_b4_cdc` (in [`rtl/wb_b4/cdc/wb_b4_cdc.sv`](../rtl/wb_b4/cdc/wb_b4_cdc.sv)).
- **SDC Constraint File (MANDATORY):** [`constraints/ihp130/wbb4_cdc.sdc`](../constraints/ihp130/wbb4_cdc.sdc).
- **Exclude `verif/`:** Never include anything from `verif/` in synthesis — it contains simulation testbenches, VIP, and formal harnesses only.

---

## 2. CRITICAL: Mandatory SDC Constraint File & `ihp-sg13cmos5l` Specificity

> **MANDATORY REQUIREMENT:**
> You **MUST** include [`constraints/ihp130/wbb4_cdc.sdc`](../constraints/ihp130/wbb4_cdc.sdc) in your LibreLane / OpenROAD / OpenSTA synthesis and Place & Route flows (`PNR_SDC_FILE` and `SIGNOFF_SDC_FILE`). **Do not synthesize or route this block without `wbb4_cdc.sdc`.**

### Why `wbb4_cdc.sdc` Is Essential

1. **Multi-Bit Gray Pointer Skew Bounding (`set_max_delay 2.0 -ignore_clock_latency`):**
   - An asynchronous FIFO relies on adjacent Gray-code transitions differing by at most 1 bit across the clock domain boundary.
   - Without the `2.0 ns` point-to-point `set_max_delay` constraint between `*u_launch_wptr*gray_q*/Q` → `*u_sync_wptr_to_rd*sync_meta_q*/D` (and `*u_launch_rptr*gray_q*/Q` → `*u_sync_rptr_to_wr*sync_meta_q*/D`), the router has no upper bound on wire detour skew between individual bits of the multi-bit Gray bus, which can corrupt FIFO pointers in silicon.
2. **Stage-0-Only Synchronizer False Paths:**
   - `wbb4_cdc.sdc` constrains **only** the Stage-0 `/D` capture pin (`*sync_meta_q*/D`) and the asynchronous `/RESET_B` entry pins of the AASD reset bridges (`*u_rst_sync_*/RESET_B`, `*u_sync_dst_rst_to_src*/RESET_B`, `*u_sync_src_rst_to_dst*/RESET_B`).
   - All `22` internal **Stage-0 → Stage-1** synchronous shift paths (`*sync_meta_q*/Q -> *sync_pipe_q*/D` and `*rst_meta_n_q*/Q -> *rst_sync_n_q*/D`) and all downstream synchronous reset recovery/removal paths (`rst_sync_o -> */RESET_B`) are deliberately left **100% timed** so OpenROAD places synchronizer stages right next to each other and preserves maximum metastability resolution slack ($T_{\text{res}}$).

### Target Technology Specificity (`ihp-sg13cmos5l` 130nm ONLY)

- This CDC subsystem and `constraints/ihp130/wbb4_cdc.sdc` are specifically engineered for the **IHP 130nm CMOS5L (`ihp-sg13cmos5l`)** standard-cell library (`sg13cmos5l_stdcell`).
- **RTL Mapping to `sg13cmos5l_dfrbpq_1`:** Because `ihp-sg13cmos5l` provides active-low asynchronous clear flip-flops (`sg13cmos5l_dfrbpq_1` / `sg13cmos5l_dfrbp_1`) and no native async-preset flip-flops, all reset bridges (`rst_sync_aasd`), active-low reset handshakes (`src_req_n_q`, `dst_evt_n_q`), and seeded registers (`0xA`/`0x5` XOR masks in `wbb4_cdc_test_regfile`) map 1-to-1 onto `sg13cmos5l_dfrbpq_1` without reset-inverter feedback loops.
- **Pin-Name Specificity:** `wbb4_cdc.sdc` references `ihp-sg13cmos5l` pin names (`/Q`, `/D`, and `/RESET_B`) and a `2.0 ns` Gray skew leash calibrated to `sg13cmos5l_dfrbpq_1` ($T_{\text{cq}} \approx 0.26\text{–}0.39\text{ ns}$). Adapt the pin names and skew budget if retargeting to another foundry PDK.

---

## 3. What NOT To Do During Backend Integration

To prevent silently breaking the CDC/RDC guarantees during synthesis and Place & Route in LibreLane / Yosys / OpenROAD, strictly avoid the following:

1. **DO NOT run `flatten -wb` or strip `keep_hierarchy` / `keep` / `dont_touch` attributes before tech mapping in Yosys:**
   - `cdc_gray_reg`, `cdc_sync_2ff`, and `rst_sync_aasd` carry `(* keep_hierarchy = "yes" *)` and `(* keep = "true", async_reg = "true", dont_touch = "true" *)`.
   - Running `flatten -wb` or unsetting `keep_hierarchy` *before* technology mapping allows Yosys `opt_merge` and `abc` to merge the Gray pointer MSB flip-flop (`wptr_gray_q[MSB]`) with the local binary counter MSB (`wptr_bin_q[MSB]`), attaching local combinational fanout to the CDC launch net and risking glitches/skew across the clock boundary.
   - If your post-mapping flow flattens the gate-level netlist for OpenROAD, always run Yosys `autoname` (standard in LibreLane) so hierarchical register names (`*u_launch_wptr*gray_q*`, `*u_sync_*sync_meta_q*`, `*u_rst_sync_*`) remain intact for `wbb4_cdc.sdc`.
2. **DO NOT apply a blanket `set_clock_groups -asynchronous` or clock-to-clock `set_false_path` between `clk_fab` and `clk_dll`:**
   - In OpenSTA / Synopsys SDC precedence, `set_clock_groups -asynchronous` and `set_false_path -from [get_clocks clk_fab] -to [get_clocks clk_dll]` **override and disable** `set_max_delay`.
   - Rely on the surgical pin-level exceptions in `constraints/ihp130/wbb4_cdc.sdc` so the `2.0 ns` Gray pointer routing leash stays strictly enforced.
3. **DO NOT false-path entire synchronizer modules (`set_false_path -to [get_cells *u_sync_*]`):**
   - Targeting `*u_sync_*` without restricting to Stage-0 (`/D` on `*sync_meta_q*`) disables timing on the synchronous **Stage-0 → Stage-1** path (`sync_meta_q -> sync_pipe_q`), letting the placer spread synchronizer flip-flops across the macro and degrading MTBF.
4. **DO NOT wire an unsynchronized reset directly to `wb_b4_cdc` or `wbb4_cdc_test_regfile`:**
   - When instantiating `wbb4_cdc_top`, connect raw `rst_fab_i` and `rst_dll_pad_i` directly to `wbb4_cdc_top` (it instantiates `u_rst_sync_fab` and `u_rst_sync_dll` internally).
   - When instantiating `wb_b4_cdc` standalone, drive both `rst_wb_i` and `rst_slv_i` from `rst_sync_aasd` bridges so reset deassertion is synchronous to `clk_wb_i` and `clk_slv_i`, respectively.

---

## 4. Top-Level Interface & Register Map (`wbb4_cdc_top`)

### Pinout (`18` Master-Domain Pins + `clk_dll_i` + `rst_dll_pad_i`)

| Signal | Direction | Width | Clock Domain | Description |
| :--- | :---: | :---: | :--- | :--- |
| `clk_fab_i` | Input | `1` | `clk_fab_i` | Wishbone B4 Master domain clock |
| `rst_fab_i` | Input | `1` | Async (`clk_fab_i`) | Active-high master-domain reset (internally AASD-synchronized) |
| `wb_cyc_i` | Input | `1` | `clk_fab_i` | Wishbone B4 cycle valid (`0` aborts in-flight burst responses) |
| `wb_stb_i` | Input | `1` | `clk_fab_i` | Wishbone B4 request strobe |
| `wb_we_i` | Input | `1` | `clk_fab_i` | Wishbone B4 write enable (`1` = Write, `0` = Read) |
| `wb_adr_i` | Input | `2` | `clk_fab_i` | Word address (`0x0`..`0x3`) |
| `wb_dat_i` | Input | `4` | `clk_fab_i` | Write data payload |
| `wb_stall_o` | Output | `1` | `clk_fab_i` | Pipelined backpressure (`1` when request FIFO is full or RDC isolating) |
| `wb_ack_o` | Output | `1` | `clk_fab_i` | Normal completion acknowledge pulse |
| `wb_err_o` | Output | `1` | `clk_fab_i` | Error completion pulse (mid-burst slave reset or watchdog timeout) |
| `wb_dat_o` | Output | `4` | `clk_fab_i` | Read data payload (valid when `wb_ack_o = 1`) |
| **Target Domain Signals** | | | | |
| `clk_dll_i` | Input | `1` | `clk_dll_i` | Asynchronous target-domain clock (e.g., internal DLL) |
| `rst_dll_pad_i` | Input | `1` | Async (`clk_dll_i`) | Direct external active-high reset for the target domain |

### Target Test Register Map (`wbb4_cdc_test_regfile` in `clk_dll_i` Domain)

| Address (`wb_adr_i`) | Name | Reset Default | Access | Description |
| :---: | :--- | :---: | :---: | :--- |
| `2'h0` | `SCRATCH_0` | `4'hA` (`1010`) | R/W | 4-bit general-purpose R/W scratchpad register 0 |
| `2'h1` | `SCRATCH_1` | `4'h5` (`0101`) | R/W | 4-bit general-purpose R/W scratchpad register 1 |
| `2'h2` | `BURST_CHG_CNT` | `4'h0` (`0000`) | R/W | Increments by `+1` on writes to `2'h2` only when `wb_dat_i != prev_wdat_q` |
| `2'h3` | `CLK_OSC_CNT` | `4'h0` (`0000`) | R/W | Free-running `+1` per `clk_dll_i` cycle counter; writing `2'h3` clears `BURST_CHG_CNT` |

---

## 5. `ihp-sg13cmos5l` Macro Sizing (`50%` Placement Density)

| `FIFO_DEPTH_LOG2` | FIFO Entries | Standard Cells | Flip-Flops | Cell Area | 50%-Density Macro Box | Area Saved |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`3` (Default)** | `8` | `1,132` | `230` | `20,290 µm²` | **`201 µm × 201 µm`** (`40,580 µm²`) | Baseline |
| **`2`** | `4` | `830` | `167` | `14,551 µm²` | **`171 µm × 171 µm`** (`29,102 µm²`) | **`-28.3%`** |
| **`1`** | `2` | `668` | `126` | `10,904 µm²` | **`148 µm × 148 µm`** (`21,809 µm²`) | **`-46.3%`** |

To shrink the macro footprint, reduce `FIFO_DEPTH_LOG2` in `wbb4_cdc_top` to `2` (`4` entries) or `1` (`2` entries; minimum valid value is `1` — do not set to `0`). All three depths (`3`, `2`, and `1`) are verified automatically (RTL + jitter, `ihp-sg13cmos5l` GLS, 3-corner STA + SDC wildcard audit, and 50-step multi-clock formal + `sv2v` LEC) via:

```bash
bash verif/tests/wb_b4_cdc/scripts/run_all_checks.sh
```
