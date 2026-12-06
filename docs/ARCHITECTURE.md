# CrocoScale_BusKit Architecture & Design Standards

This document defines the directory taxonomy, RTL engineering contract, and multi-protocol conventions used across **CrocoScale_BusKit**.

---

## 1. Protocol-First Directory Taxonomy

CrocoScale_BusKit organizes synthesizable RTL by bus protocol and functional category under `rtl/`, paired with root-relative synthesis filelists under `filelists/` and matching per-protocol test directories under `verif/tests/`:

| Protocol Root | Scope | Active Categories | Planned Expansion Slots |
| :--- | :--- | :--- | :--- |
| `rtl/common/` | Protocol-agnostic primitives | `cdc/`, `security/` | `fifo/`, `arbiter/`, `skid/` |
| `rtl/axi4/` | AMBA AXI4-Full | `decoupler/`, `watchdog/` | `reg_slice/`, `cdc/`, `interconnect/`, `analyzer/` |
| `rtl/axil/` | AMBA AXI4-Lite | `decoupler/`, `watchdog/` | `reg_slice/`, `cdc/`, `interconnect/`, `analyzer/` |
| `rtl/wb_b4/` | Wishbone B4 Pipelined (default WB target) | `cdc/` | `reg_slice/`, `decoupler/`, `interconnect/`, `analyzer/` |
| `rtl/wb_b3/` | Wishbone B3 Classic (only when incompatible with B4) | *(reserved)* | Standalone B3-only blocks |
| `rtl/bridges/` | Cross-protocol adapters | `axil_to_wb/`, `wb_to_axi4/` | `axi4_to_axil/`, `wb_b4_to_b3/`, `axil_to_axi4/` |

### Wishbone B4-First / B3-Separate Policy

- New Wishbone components target **Wishbone B4 Pipelined** (`CYC`, `STB`, `STALL`, `ACK`, `ERR`, `WE`, `ADR`, `SEL`, `DAT`) by default under `rtl/wb_b4/`.
- Where a component cleanly supports both B4 Pipelined and B3 Classic/Registered-Feedback via a lightweight parameter or mode pin without duplicating silicon (as in `axil_to_wb_bridge` and `wb_to_axi4_bridge`), it lives under a single verified core.
- Where Wishbone B3 Classic semantics are structurally incompatible with a B4 Pipelined design, place the dedicated B3 component cleanly in `rtl/wb_b3/` rather than complicating the B4 datapath with timing-heavy mode muxes.

---

## 2. Silicon-First RTL Engineering Contract

Every RTL module committed to `rtl/` adheres to five strict hardware design rules:

1. **Minimal Flip-Flop & Gate Discipline**:
   - Every register stage must justify its timing, protocol-safety, or throughput role.
   - Zero-overhead wrappers (such as `axil_to_wb_bridge` and `wb_to_axi4_bridge`) expose idiomatic standard port names while letting synthesis constant-fold unused switch paths to `0` extra flip-flops.
2. **Clean Timing Boundaries (No Comb-Through Critical Paths)**:
   - Firewalls, decouplers, and bridges avoid combinational feedthrough paths from untrusted or high-fanout master/slave ports across to the opposite bus boundary.
   - Pre-computed 1-bit flags (e.g., last-beat indicators and pure-FF stall outputs) keep boundary logic depth low so SoC crossbars and soft-logic fabrics close timing cleanly on 5-metal processes.
3. **Zero Latches & Zero Combinational Loops**:
   - Every module must pass Yosys/Slang `scc -expect 0` and `select -assert-none t:$dlatch t:$adlatch t:$dlatchsr` automatically via `verif/runners/run_lec_gate.sh`.
4. **Target PDK Discipline (`ihp-sg13cmos5l`)**:
   - All resets use standard active-low asynchronous reset conventions compatible with `sg13cmos5l_dfrbpq_1` (avoiding native async-preset flip-flop assumptions and reset-inverter feedback loops).
   - CDC launch flops and synchronizers preserve explicit `(* keep_hierarchy = "yes" *)` and `(* keep = "true", async_reg = "true", dont_touch = "true" *)` attributes so synthesis never merges CDC launch nets with local combinational cones.
5. **Simulator & Transpiler Portability**:
   - Synthesizable RTL uses clean SystemVerilog-2012 constructs that compile cleanly across Vivado `xsim`, Icarus Verilog (`-g2012`), Yosys/Slang, and `sv2v` (IEEE 1364-2001 export).
   - No hardcoded host paths, no vendor-specific black boxes in `rtl/`, and no synthesis-breaking verification hooks left unguarded outside `` `ifdef FORMAL `` or `` `ifdef SIM_CDC_JITTER ``.

---

## 3. Synthesis Filelists (`filelists/`)

- Every `.f` file in `filelists/` lists **synthesizable RTL only** in bottom-up dependency order, with all paths **relative to the `CrocoScale_BusKit/` repository root** and Unix `LF` line endings.
- Verification VIP, testbenches, formal harnesses, and behavioral stubs are strictly isolated under `verif/` and never referenced by `filelists/*.f`.
- Consumers integrating a single subsystem (e.g., `filelists/axi4_decoupler.f` or `filelists/wb_b4_cdc.f`) pull only the exact dependencies required for that block.
