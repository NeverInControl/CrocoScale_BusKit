# CrocoScale_BusKit Verification Methodology

This document describes the seven-pillar verification methodology implemented inside `verif/` for signing off AXI4-Full, AXI4-Lite, Wishbone B3/B4, CDC/RDC, and cross-protocol bridge IP in **CrocoScale_BusKit**.

---

## Pillar 1: Always-On Passive Protocol Monitors & Byte-Exact Scoreboard

### Overflow-Free Passive Monitors (`axil_protocol_monitor`, `axi4_protocol_monitor`)

Passive monitors sit directly on **trusted bus boundaries** and remain enabled (`enable_i = 1'b1`) through decouple transitions, force-kills, and watchdog timeout events.

Key protocol invariants enforced every clock cycle:

1. **4-State `X`/`Z` Isolation**: Checks all handshake control lines unconditionally, and all channel payload signals whenever `VALID=1`. Any `X` leaking across a firewall or decoupler immediately increments `err_count_o`.
2. **AMBA Stability Under Backpressure**: Latches all payload fields whenever `VALID && !READY` and asserts that `VALID` remains `1` and payload bits remain bit-identical until `READY=1`.
3. **Overflow-Free Causal Ordering**: Uses pending-delta counters (`b_aw_pend_q`, `b_wlast_pend_q`, `ar_q_cnt_q`) plus an `early_wlast_cnt_q` tracker supporting early-`W` bursts (`W`/`WLAST` before `AW`), same-cycle 1-beat `AW + WLAST` handshakes, and zero-latency responses without wraparound false positives on long runs.
4. **Exact AMBA AXI4 §A3.4.1 Burst Geometry**:
   - `AWSIZE` / `ARSIZE` <= `log2(DATA_WIDTH / 8)`
   - `AWBURST` / `ARBURST` != `2'b11` (reserved)
   - `FIXED` burst length <= `15` (1–16 beats)
   - `WRAP` burst length in `{1, 3, 7, 15}` (2, 4, 8, or 16 beats) and start address aligned to transfer size
   - `INCR` burst aligned end address does not cross a 4 KB (`0x1000`) boundary
5. **WLAST / RLAST Beat Framing & Optional In-Order ID Checking**: Verifies `WLAST` / `RLAST` asserts strictly on beat `LEN` and verifies `BID == AWID` / `RID == ARID` when `CHECK_IN_ORDER_ID = 1`.

### Byte-Exact Shadow-RAM Scoreboard (`axi_scoreboard`)

The scoreboard passively taps the downstream AXI4 port and maintains two byte-addressed memories (`obs_mem[]` updated passively via decoupled `aw_q`/`w_q` FIFOs, and `gold_mem[]` updated by the testbench). Calling `verify_all_mem()` asserts byte-for-byte equivalence across the address space, `verify_quiescent()` asserts zero dangling obligations, and `prot_en_i = 1` immediately flags any nonzero-strobe write reaching protected memory (`addr >= prot_base_i`).

---

## Pillar 2: Exhaustive 5×5 `(Master × Slave)` Handshake Matrix, Aborts & `X`-Storms

Bus deadlocks often emerge only under specific channel arrival orders (e.g., `W`-before-`AW` meeting a `CONJOINT` slave, or `LATE_READY` meeting a full skid buffer). The BFMs parameterize timing orthogonally via `mode_i`:

### Master Timing Modes (`axi4_master_bfm` / `axil_master_bfm`)

| Constant | Value | Behavior |
| :--- | :---: | :--- |
| `AXI_M_STRICT_SEQ` | `0` | Asserts `AWVALID=1, WVALID=0`; waits for `AWREADY` before presenting `WVALID` |
| `AXI_M_CONCURRENT` | `1` | Asserts `AWVALID` and `WVALID` on the exact same cycle |
| `AXI_M_DATA_FIRST` | `2` | Presents `W` beat(s) one cycle before `AWVALID` (early-`W` ordering) |
| `AXI_M_LATE_READY` | `3` | Delays `BREADY`/`RREADY` for 3+ cycles after request completion |
| `AXI_M_EARLY_READY` | `4` | Asserts `BREADY`/`RREADY` before request completes |
| `AXI_M_RANDOM` | `5` | Pseudo-random per-cycle bubbles on `AW`/`W`/`B`/`R` and randomized `W`-before-`AW` ordering |

### Slave Timing Modes (`axi4_slave_bfm` / `axil_slave_bfm`)

| Constant | Value | Behavior |
| :--- | :---: | :--- |
| `AXI_S_DEFAULT_RDY` | `0` | Asserts `READY` whenever internal queues have capacity |
| `AXI_S_CONJOINT` | `1` | Waits for `AWVALID && WVALID` before asserting `AWREADY` and `WREADY` |
| `AXI_S_ADDR_FIRST` | `2` | Accepts `AW` before asserting `WREADY` |
| `AXI_S_DATA_FIRST` | `3` | Accepts early `W` beat before asserting `AWREADY` |
| `AXI_S_SLOW_RDY` | `4` | Inserts fixed `SLOW_WAITS` stall cycles before every `READY` |
| `AXI_S_RANDOM` | `5` | Pseudo-random per-cycle `READY` gating and `B`/`R` latency jitter |
| `AXI_S_HANG` | `6` | Dead/hung slave (`READY=0`, `BVALID=0`, `RVALID=0`) for watchdog timeout testing |
| `AXI_S_XSTORM` | `7` | Drives `1'bx` on every slave output pin for 4-state isolation audits |

Under AMBA AXI4 §A3.3.1, a direct wire between `AXI_M_STRICT_SEQ` and `AXI_S_CONJOINT`/`AXI_S_DATA_FIRST` creates a legal cyclic wait (`23/25` direct wire pairs). Any properly registered decoupler, skid buffer, or FIFO breaks the cycle so all **`25/25`** `(5 × 5)` pairs complete cleanly with zero deadlock.

---

## Pillar 3: Constrained-Random Burst Stress & 12-Class Adversarial Fault Injection

### Legal Burst Generator & Exact §A3.4.1 / §A3.4.3 Math (`verif/pkg/axi_vip_funcs.svh`)

- `axi_vip_prng()`: Deterministic xorshift32 PRNG producing bit-identical streams across Vivado `xsim`, Icarus Verilog, and Verilator.
- `axi_vip_next_addr()`: Exact AMBA §A3.4.1 beat-to-beat address stepping for `FIXED`, unaligned/narrow `INCR`, and power-of-two `WRAP`.
- `axi_vip_lane_mask32()` / `axi_vip_rand_strb32()`: Ensures every narrow (`1B`/`2B`) or unaligned write drives `WSTRB` strictly inside AMBA §A3.4.3 active byte lanes (with optional legal `4'b0000` beats).
- `axi_vip_gen_legal_burst()`: Generates randomized `INCR`/`WRAP`/`FIXED` descriptors confined within a 4 KB window.

### 12-Class Pin-Level Adversarial Master Fault Suite (`axi4_master_bfm.inject_fault`)

| Constant | ID | Attack Description | Expected Firewall / Watchdog Behavior |
| :--- | :---: | :--- | :--- |
| `AXI_FLT_PMP_OOB_WR` | `0` | Multi-beat write targeting `forbidden_addr` | Pre-commit squash; 0 downstream `AW`; PMP W fault latched |
| `AXI_FLT_PMP_STRADDLE` | `1` | Legal start address straddling into forbidden page | End-address PMP check squashes entire burst pre-commit |
| `AXI_FLT_W_BEFORE_PMP` | `2` | Poison `W` beat sent prior to illegal `AW` | Poison beat drained/squashed; 0 bytes reach RAM |
| `AXI_FLT_PMP_OOB_RD` | `3` | Multi-beat read targeting `forbidden_addr` | Pre-commit squash; 0 downstream `AR`; PMP R fault latched |
| `AXI_FLT_4K_CROSS` | `4` | `INCR` burst crossing a 4 KB boundary | Protocol watchdog flags violation and isolates/squashes |
| `AXI_FLT_ILLEGAL_SIZE` | `5` | `AWSIZE = 3` (8B) on a 32-bit (4B) bus | Protocol watchdog flags illegal size |
| `AXI_FLT_ILLEGAL_BURST` | `6` | Reserved `BURST=2'b11` or non-power-of-2 `WRAP` | Protocol watchdog flags illegal burst geometry |
| `AXI_FLT_EARLY_WLAST` | `7` | `WLAST=1` on beat 0 of a 4-beat burst | Watchdog trips; decoupler zero-strobe flushes remaining beats |
| `AXI_FLT_MISSING_WLAST` | `8` | `WLAST=0` on final beat of a 2-beat burst | Watchdog trips; decoupler synthesizes `WLAST=1, WSTRB=0` |
| `AXI_FLT_DROP_VALID` | `9` | Drops `ARVALID` while `!ARREADY` + stalls `RREADY=0` | Watchdog catches valid-drop / timeout |
| `AXI_FLT_AW_NO_W_HANG` | `10` | Issues valid `AW` then holds `WVALID=0` forever | Watchdog timeout trips; decoupler flushes `AWLEN+1` zero-strobe beats |
| `AXI_FLT_ILLEGAL_WSTRB` | `11` | Narrow/unaligned write with out-of-lane `WSTRB` bit | Master watchdog (`PRECOMMIT_WSTRB=1`) squashes beat pre-commit (`WSTRB=0`) |

### Multi-Outstanding Pipelining & 8-Mode Hostile Slave Injectors

- `axi4_master_bfm` provides `set_pipe_desc()`, `write_bursts_pipelined()`, and `read_bursts_pipelined()` for throughput verification of `MAX_OUTSTANDING > 1` blocks.
- `axi4_slave_bfm` provides zero-port-change adversarial tasks (`arm_fault_corrupt_bid`, `arm_fault_corrupt_rid`, `arm_fault_early_rlast`, `arm_fault_missing_rlast`, `arm_fault_unsolicited_b`, `arm_fault_unsolicited_r`, `arm_fault_drop_bvalid`, `arm_fault_drop_rvalid`, `clear_faults`) to verify untrusted-slave decouplers and slave watchdogs.

---

## Pillar 4: Wishbone B3/B4 Verification & Dual-Clock CDC/RDC Torture Suite

### Wishbone B3/B4 Monitor & BFMs (`verif/monitors/wb_protocol_monitor.sv`, `verif/bfm/wb_*_bfm.sv`)

- **`wb_protocol_monitor`**: Enforces Wishbone Rule 3.05 (zero `ACK`/`ERR`/`RTY` when `CYC=0`, or when `STB=0` in B3), Rule 3.35 (strict mutual exclusion of `ACK`/`ERR`/`RTY`), request stability while stalled/waiting, B4 pipelined request/response conservation, and 4-state `X`/`Z` checking.
- **`wb_master_bfm`**: Supports B3 Classic (`b3_single`), B3 Registered-Feedback bursts (`b3_burst`), 10-wire B4 Pipelined streaming (`b4_pipe_stream`), multi-beat B4 bursts (`b4_burst`), and mid-burst `CYC=0` aborts (`b4_abort_at`), returning exact cycle counts for bandwidth assertions.
- **`wb_slave_bfm`**: Supports `WB_S_B3_ZERO` (0-wait combinational), `WB_S_B3_WAIT`, `WB_S_B4_PIPE` (depth-8 pipelined queue), `WB_S_RANDOM`, `WB_S_ERR`, `WB_S_RTY`, `WB_S_HANG`, and `WB_S_XSTORM`.

### Dual-Clock CDC & Async-Reset RDC Suite (`verif/cdc/cdc_clk_rst_gen.sv`, `verif/formal/f_cdc_props.sv`)

1. **Dynamic Simulation Stress (`cdc_clk_rst_gen`)**: Supports live clock-ratio sweeps (`1:1`, `3:1`, `1:3`, non-integer `5.0:7.3`, `10:1`), staggered reset deassertion, mid-burst asynchronous domain reset injection, 0 Hz dead-clock flatline & recovery, and sub-cycle reset glitches.
2. **Multi-Clock Formal (`verif/runners/run_formal.sh --multiclock`)**: Uses Yosys `read_verilog -sv -formal` + `clk2fflogic` + `yosys-smtbmc --presat` with `@($global_clock)` primitives (`f_cdc_gray_checker`, `f_cdc_round_counter`).
3. **Silicon Sign-Off (`verif/tests/wb_b4_cdc/scripts/run_all_checks.sh`)**: Runs RTL jitter simulation (`FIFO_DEPTH_LOG2 = 3, 2, 1`), `ihp-sg13cmos5l` gate-level simulation with uncorrelated per-bit 2.0 ns CDC wire skew injection on Stage-0 synchronizer flops, 3-corner NLDM STA (`slow`/`typ`/`fast`) with automated `wbb4_cdc.sdc` wildcard validation, 50-step multi-clock formal BMC + cover + unbounded k-induction, and `sv2v` `-g2001` equivalence proofs.

---

## Pillar 5: Official AMD/Xilinx 160-Rule Protocol Checker Sign-Off

`verif/monitors/xilinx_pc_wrapper.sv` wraps Vivado's `axi_protocol_checker_v2_0_21_top` into `xilinx_pc_axi4` and `xilinx_pc_axil`:

- Without `-d USE_XILINX_PC`, both wrappers compile into passive zero-overhead stubs so every testbench runs unchanged in Icarus Verilog and fast `-O3` `xsim`.
- With `run_xsim.ps1 -UseXilinxPC`, Vivado's `sc_util_v1_0` and `axi_protocol_checker_v2_0` are dynamically resolved from `$env:XILINX_VIVADO`.
- Reset must remain asserted for at least `16` clock cycles (`repeat (20) @(posedge clk);` in all BusKit testbenches).
- **Automated Vivado `axi_protocol_checker_v2_0_21` Erratum Triage**:
  - Line 3809 (`WLastPush_Internal = (WCountIn == AWLENOut+1) ? 1'b1 : WLastPush`) omits `!AWEmpty`, causing false `BIT(21)` (`AXI_ERRM_WDATA_NUM`) and cascading `BIT(22)` (`AXI_ERRM_WSTRB`) errors when a legal multi-beat `W`-before-`AW` burst hits `WCountIn == stale_AWLENOut + 1` while `AWCMD` is empty.
  - `xilinx_pc_axi4` mirrors XPC's `AWCMD` ring-buffer/counter state from the bus pins and automatically tags every `BIT(21)`/`BIT(22)` hit as `[XPC_ERRATUM_CONFIRMED]` (exact L3809 trigger observed), `[XPC_ERRATUM_POSSIBLE]` (prior early-`W` traffic), or `[XPC_VERIFIED_REAL]` (no early-`W` trigger — genuine DUT violation), and tags `BIT(79)`/`BIT(80)` CAM overflows as `[XPC_CAPACITY_LIMIT]`.
  - `run_xsim.ps1` prints a dedicated **Xilinx PC Triage Summary** cross-checking `[XPC_ERRATUM_CONFIRMED]` against BusKit's `axi4_protocol_monitor`. By default it still flags the run so tool errata are never silently buried; passing `-AllowKnownXpcErrata` (and optionally `MASK_KNOWN_ERRATA = 1'b1` on `xilinx_pc_axi4`) accepts a run only when *all* XPC hits are confirmed L3809 false positives and BusKit's monitors report 0 errors.
  - `axi4_slave_bfm` defaults `RANDOM_EARLY_W = 1'b0` in `AXI_S_RANDOM` to avoid unnecessary XPC L3809 noise while keeping `AXI_S_DATA_FIRST` and `axi4_protocol_monitor` fully active.

---

## Pillar 6: Single-Clock Formal Verification & 2-Stage Unbounded Gate LEC

### Drop-In Formal Checkers (`verif/formal/f_axil_props.sv`, `verif/formal/f_axi4_props.sv`)

Parameterized via `ASSUME_MASTER` and `ASSUME_SLAVE`, the same module acts as a subordinate-port checker (`1,0`), manager-port checker (`0,1`), or internal bus monitor (`0,0`). `verif/runners/run_formal.sh` supports:

- `--mode bmc`: Bounded Model Checking with VCD counterexample dump on failure.
- `--mode cover`: Non-vacuity proof confirming all reachable witnesses are hit.
- `--mode induct`: Base-case BMC + unbounded temporal k-induction ($t = 0 \dots \infty$).

### 2-Stage Unbounded RTL-to-Gate LEC (`verif/runners/run_lec_gate.sh`)

Proves bit-exact mathematical equivalence between SystemVerilog RTL and the post-ABC `ihp-sg13cmos5l` standard-cell gate netlist across all input combinations:

1. **Stage 0 (Structural Lint Gate)**: `scc -expect 0` (zero combinational loops) and `select -assert-none t:$dlatch t:$adlatch t:$dlatchsr` (zero inferred latches).
2. **Stage 1 (`RTL Gold === Post-dfflibmap`)**: Synthesizes with `synth -nofsm`, maps flip-flops via `dfflibmap`, and proves sequential equivalence via `equiv_make`, `equiv_simple`, `equiv_induct -seq 4`, and `equiv_status -assert`.
3. **Stage 2 (`Post-dfflibmap === Post-ABC Gate Netlist`)**: Extracts exact behavioral equations for every mapped standard cell directly from the target `.lib` using `verif/formal/lec_liberty_extract.py`, turns every `$sdff` into an exact PI/PO cutpoint via `async2sync; expose -evert-dff t:$sdff; delete t:$sdff`, and proves combinational equivalence of every output and flip-flop cone via `miter -equiv -flatten -make_assert` + `sat -verify -prove-asserts`.

---

## Pillar 7: Vivado `sbct` Code Coverage & Cross-Simulator Portability

- `verif/runners/run_xsim.ps1 -Coverage` automates Vivado `xelab -cc_type sbct` + `xcrg` reporting (using a relative `-cov_db_dir covdb` to avoid Vivado Windows path-escaping bugs) and prints a per-file **Statement / Branch / Condition / Toggle** table.
- All VIP modules and testbenches maintain strict compatibility across **Vivado `xsim`** and **Icarus Verilog 12.0 (`-g2012`)**: no unpacked-array task arguments, explicit loop width extension in `task automatic`, strict non-blocking (`<=`) output commits in slave BFM `always_ff` blocks, and direct inclusion of `verif/pkg/axi_vip_funcs.svh`.
