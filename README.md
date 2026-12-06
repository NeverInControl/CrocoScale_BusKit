# CrocoScale_BusKit

**CrocoScale_BusKit** is a modular, silicon-proven, open-source SystemVerilog bus IP library and unified verification suite targeting ultra-resource-constrained Edge SoCs and ASICs (characterized on **IHP 130nm CMOS5L, `ihp-sg13cmos5l`**).

Every IP block is engineered for minimal flip-flop count, clean registered timing boundaries, zero inferred latches, zero combinational loops, and exhaustive verification across **simulation**, **160-rule AMD/Xilinx AMBA Protocol Checking**, **formal BMC / cover / unbounded temporal k-induction**, **multi-clock CDC/RDC torture testing**, and **2-stage unbounded RTL-to-standard-cell Gate LEC**.

> **Tapeout Notice (`wb_b4_cdc` / `wbb4_cdc_top`):** If you are synthesizing the Wishbone B4 asynchronous CDC bridge for IHP 130nm (`ihp-sg13cmos5l`), you **must** include [`constraints/ihp130/wbb4_cdc.sdc`](constraints/ihp130/wbb4_cdc.sdc) in your PnR and sign-off flows. See [`docs/IHP130_CDC_GUIDE.md`](docs/IHP130_CDC_GUIDE.md) for mandatory backend rules and macro sizing.

---

## IP Catalog

### Common Primitives (`rtl/common/`)

| Module | Filelist | Description |
| :--- | :--- | :--- |
| `cdc_gray_reg`, `cdc_sync_2ff`, `rst_sync_aasd`, `cdc_reset_ctrlr`, `cdc_fifo_gray_clearable` | [`filelists/common_cdc.f`](filelists/common_cdc.f) | Hardened CDC launch registers (`keep_hierarchy`), 2-FF synchronizers, AASD reset bridges, dual-domain reset handshake controller, and clearable Gray-coded async FIFO. |
| `pmp_math` | [`filelists/pmp_math.f`](filelists/pmp_math.f) | Purely combinational, parameterizable multi-region Physical Memory Protection (PMP) range checker with end-address burst-straddle detection. |

### AXI4-Full (`rtl/axi4/`)

| Module | Filelist | Description |
| :--- | :--- | :--- |
| `axi_decoupler` | [`filelists/axi4_decoupler.f`](filelists/axi4_decoupler.f) | Omnidirectional (`UNTRUSTED_MASTER` / `UNTRUSTED_SLAVE` / peer-to-peer) AXI4 firewall & isolation decoupler with registered boundary stages, pre-commit PMP checking, synthetic zero-strobe write flushing, synthetic read-drain error completion, and configurable `MAX_OUTSTANDING`. |
| `axi_watchdog_master_monitor` | [`filelists/axi4_watchdogs.f`](filelists/axi4_watchdogs.f) | AXI4 master protocol monitor (variable `ADDR_WIDTH`/`DATA_WIDTH`) checking 4 KB boundary crossing, illegal `SIZE`/`BURST`, `WLAST` framing, AMBA §A3.4.3 narrow/unaligned `WSTRB` lane legality (`PRECOMMIT_WSTRB`), valid-drop, registered payload stability, timeout, and opt-in `MAX_OUTSTANDING` + `AW`/`W` desync overflow (`ENABLE_OVERFLOW_CHECK`). |
| `axi_watchdog_slave_monitor` | [`filelists/axi4_watchdogs.f`](filelists/axi4_watchdogs.f) | AXI4 slave protocol monitor checking 0-cycle-safe unsolicited `B`/`R` responses, `BID`/`RID` matching, `RLAST` framing, forbidden non-exclusive `EXOKAY`, valid-drop, registered payload stability, response timeout, and opt-in `MAX_OUTSTANDING` overflow (`ENABLE_OVERFLOW_CHECK`). |

### AXI4-Lite (`rtl/axil/`)

| Module | Filelist | Description |
| :--- | :--- | :--- |
| `axil_decoupler` | [`filelists/axil_decoupler.f`](filelists/axil_decoupler.f) | Omnidirectional AXI4-Lite firewall & isolation decoupler with clean registered boundaries, pre-commit PMP protection, and protocol-safe kill/drain FSMs. |
| `axil_watchdog_master_monitor` | [`filelists/axil_watchdogs.f`](filelists/axil_watchdogs.f) | AXI4-Lite master protocol monitor for valid-drop, registered payload stability, channel hang timeout, and opt-in `MAX_OUTSTANDING` + `AW`/`W` desync overflow (`ENABLE_OVERFLOW_CHECK`). |
| `axil_watchdog_slave_monitor` | [`filelists/axil_watchdogs.f`](filelists/axil_watchdogs.f) | AXI4-Lite slave protocol monitor with 0-cycle combinational response safety, unsolicited `B`/`R` detection, forbidden `EXOKAY` detection, stability checking, timeout, and opt-in `MAX_OUTSTANDING` overflow (`ENABLE_OVERFLOW_CHECK`). |

### Wishbone B4 (`rtl/wb_b4/`)

| Module | Filelist | Description |
| :--- | :--- | :--- |
| `wb_b4_cdc` | [`filelists/wb_b4_cdc.f`](filelists/wb_b4_cdc.f) | Asynchronous dual-clock Wishbone B4 pipelined CDC + RDC bridge with Gray-coded request/response FIFOs, bidirectional reset synchronization, mid-burst `CYC=0` abort recovery, and dead-clock watchdog protection. |
| `wbb4_cdc_top` (+ `wbb4_cdc_test_regfile`) | [`filelists/wbb4_cdc_top.f`](filelists/wbb4_cdc_top.f) | Standalone tapeout-ready wrapper pairing `wb_b4_cdc` with internal AASD reset bridges (`u_rst_sync_fab`, `u_rst_sync_dll`) and a 4-register silicon bring-up target. |

### Cross-Protocol Bridges (`rtl/bridges/`)

| Module | Filelist | Description |
| :--- | :--- | :--- |
| `axil_to_wb_bridge` / `bridge_soc_to_fabric_slave` | [`filelists/bridge_axil_to_wb.f`](filelists/bridge_axil_to_wb.f) | AXI4-Lite subordinate to Wishbone B3 Classic / B4 Pipelined master bridge (supports `ERR -> SLVERR`, `RTY` retry backoff, and optional timeout rescue). `axil_to_wb_bridge` provides clean standard Wishbone port names at 0-FF overhead; `bridge_soc_to_fabric_slave` exposes dynamic AXI/WB pin-mux bypass (`cfg_wb_enable`). |
| `wb_to_axi4_bridge` / `bridge_fabric_master_to_soc` | [`filelists/bridge_wb_to_axi4.f`](filelists/bridge_wb_to_axi4.f) | High-throughput Wishbone B3 (Classic & Registered-Feedback bursts) and B4 Pipelined (10-wire streaming & explicit multi-beat bursts) master to full AXI4 manager bridge with pure-FF stall paths, automatic FF-to-FF 4 KB boundary splitting, and safe mid-burst `CYC=0` zombie draining. |

---

## Measured `ihp-sg13cmos5l` Synthesis PPA

Synthesized with Yosys + ABC against `sg13cmos5l_stdcell_typ_1p20V_25C.lib` (130nm CMOS5L) and verified via 2-stage unbounded RTL-to-Gate LEC (`0` latches, `0` combinational loops):

| Module | Configuration | Flip-Flops | Cell Area (`µm²`) |
| :--- | :--- | :---: | :---: |
| `pmp_math` | 2 regions, `32`-bit / `64`-bit (`ADDR_WIDTH`/`DATA_WIDTH`) | `0` / `0` | `6,428` / `14,691` |
| `axil_decoupler` | `(UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1)` | `158` | `11,677` |
| `axi_decoupler` | `(1,0)` / `(0,1)`, `AXI_ID_WIDTH=8`, `MAX_OUTSTANDING=1` | `359` / `427` | `27,818` / `32,954` |
| `axi_watchdog_master_monitor` | Default (`AXI_ID_WIDTH=8`, `LIMIT=512`, `WSTRB=1`) | `110` | `10,249` |
| `axi_watchdog_slave_monitor` | Default (`AXI_ID_WIDTH=8`, `LIMIT=512`) | `66` | `6,214` |
| `axil_watchdog_master_monitor` | Default (`LIMIT=512`) | `38` | `2,901` |
| `axil_watchdog_slave_monitor` | Default (`LIMIT=512`, `EXOKAY=1`) | `42` | `3,268` |
| `bridge_soc_to_fabric_slave` | Dynamic AXI/WB switch core (`32`-bit) | `107` | `10,805` |
| `axil_to_wb_bridge` | Native Wishbone wrapper (`32`-bit / `64`-bit, `0` extra FFs) | `107` / `207` | `8,194` / `15,466` |
| `bridge_fabric_master_to_soc` | Dynamic AXI/WB switch (`32`-bit: B3+B4 / `WB_B4_PIPELINED=1`) | `288` / `249` | `31,086` / `27,461` |
| `wb_to_axi4_bridge` | Native Wishbone wrapper (`32`-bit / `64`-bit, `0` extra FFs) | `288` / `486` | `27,586` / `43,702` |
| `wbb4_cdc_top` | `FIFO_DEPTH_LOG2 = 3 / 2 / 1` | `230` / `167` / `126` | `20,290` / `14,551` / `10,904` |

*(Both `axil_to_wb_bridge` and `wb_to_axi4_bridge` constant-fold the underlying bypass multiplexers during synthesis, adding zero flip-flops and saving 14–24% cell area compared to the switch-bridge cores.)*

---

## Repository Structure

```text
CrocoScale_BusKit/
├── README.md
├── docs/
│   ├── ARCHITECTURE.md               # Taxonomy, silicon PPA rules, B4-first / B3-separate convention
│   ├── IHP130_CDC_GUIDE.md           # Mandatory wbb4_cdc.sdc backend rules, pinout, macro sizing
│   ├── VERIFICATION_METHODOLOGY.md   # 7-pillar simulation, XPC, formal, CDC & Gate LEC guide
│   └── INTEGRATING_NEW_IP.md         # Contributor cookbook for adding new BusKit components
├── constraints/
│   └── ihp130/
│       └── wbb4_cdc.sdc              # Mandatory IHP 130nm timing constraints for wb_b4_cdc / wbb4_cdc_top
├── filelists/                        # Modular synthesis filelists (paths relative to repo root)
│   ├── common_cdc.f
│   ├── pmp_math.f
│   ├── axi4_decoupler.f
│   ├── axi4_watchdogs.f
│   ├── axil_decoupler.f
│   ├── axil_watchdogs.f
│   ├── wb_b4_cdc.f
│   ├── wbb4_cdc_top.f
│   ├── bridge_axil_to_wb.f
│   ├── bridge_wb_to_axi4.f
│   └── buskit_all.f
├── rtl/                              # Synthesizable SystemVerilog RTL only
│   ├── common/
│   │   ├── cdc/                      # cdc_gray_reg, cdc_sync_2ff, rst_sync_aasd, cdc_reset_ctrlr, cdc_fifo_gray_clearable
│   │   └── security/                 # pmp_math
│   ├── axi4/
│   │   ├── decoupler/                # axi_decoupler
│   │   └── watchdog/                 # axi_watchdog_master_monitor, axi_watchdog_slave_monitor
│   ├── axil/
│   │   ├── decoupler/                # axil_decoupler
│   │   └── watchdog/                 # axil_watchdog_master_monitor, axil_watchdog_slave_monitor
│   ├── wb_b4/
│   │   └── cdc/                      # wb_b4_cdc, wbb4_cdc_test_regfile, wbb4_cdc_top
│   └── bridges/
│       ├── axil_to_wb/               # bridge_soc_to_fabric_slave, axil_to_wb_bridge
│       └── wb_to_axi4/               # bridge_fabric_master_to_soc, wb_to_axi4_bridge
└── verif/                            # Unified Verification Suite (Simulation, Formal, CDC, Gate LEC)
    ├── run_all.ps1                   # Windows Vivado xsim + 160-rule Xilinx PC + sbct coverage suite
    ├── run_all.sh                    # Linux/WSL Icarus, Formal, 2-Stage Gate LEC & wbb4_cdc sign-off suite
    ├── pkg/                          # axi_vip_funcs.svh, axi_vip_pkg.sv
    ├── bfm/                          # axi4_*, axil_*, wb_* master & slave BFMs
    ├── cdc/                          # cdc_clk_rst_gen.sv
    ├── monitors/                     # axi4/axil/wb protocol monitors, axi_scoreboard, xilinx_pc_wrapper
    ├── formal/                       # f_axil_props, f_axi4_props, f_cdc_props, lec_liberty_extract.py
    ├── filelists/                    # buskit_vip.f
    ├── runners/                      # run_xsim.ps1, run_iverilog.sh, run_formal.sh, run_lec_gate.sh
    ├── templates/                    # Plug-and-play AXI4, AXI4-Lite & AXI4-CDC starter testbenches
    ├── selftest/                     # tb_vip_selftest.sv
    └── tests/                        # Per-IP simulation, formal & sign-off suites
        ├── common/
        ├── axi4/
        ├── axil/
        ├── bridges/
        └── wb_b4_cdc/
```

Planned expansion slots inside `rtl/` follow the same protocol-first layout (e.g., `rtl/{axi4,axil,wb_b4}/{reg_slice,cdc,interconnect,analyzer}/`, plus `rtl/wb_b3/` only where Wishbone B3 Classic components cannot share a Wishbone B4 core).

---

## Quick Start

### 1. Windows Vivado `xsim` + 160-Rule AMD/Xilinx Protocol Checker

Ensure `xsim` is on `PATH` (or set `$env:XILINX_VIVADO` to your Vivado installation directory):

```powershell
# Run all 9 xsim testbenches with AMD/Xilinx 160-rule Protocol Checker enabled
.\verif\run_all.ps1

# Run with multi-seed stress and Statement/Branch/Condition/Toggle coverage
.\verif\run_all.ps1 -Coverage -Seeds @("C0C05CA1","51C0DE99")

# Run a single suite (regex filter)
.\verif\run_all.ps1 -Only bridges
```

### 2. Linux / WSL Open-Source Suite (Icarus Verilog, Yosys/Slang Formal, Gate LEC & `wbb4_cdc` Sign-Off)

Requires `iverilog`, `yosys` (with `slang` plugin), `yosys-smtbmc` + `yices`, `python3`, `sv2v`, and `PDK_ROOT` pointing to `ihp-sg13cmos5l` (defaults to `$HOME/.ciel/ihp-sg13/ihp-sg13cmos5l`):

```bash
# Run everything (Icarus simulation + all formal proofs + ihp-sg13cmos5l Gate LEC + wbb4_cdc GLS/STA/Formal)
bash verif/run_all.sh --all

# Run individual verification stages
bash verif/run_all.sh --sim       # Icarus Verilog (-g2012) portability suite
bash verif/run_all.sh --formal    # Single-clock & multi-clock BMC, Cover, and k-Induction
bash verif/run_all.sh --lec       # 0-latch/0-loop lint + 2-stage unbounded ihp-sg13cmos5l Gate LEC
bash verif/run_all.sh --cdc-full  # Full wbb4_cdc jitter sim, GLS, 3-corner STA, SDC validation & 50-step formal
```

---

## Documentation Index

- **[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)** — Design principles, protocol taxonomy, pure-FF boundary discipline, and repository expansion conventions.
- **[`docs/IHP130_CDC_GUIDE.md`](docs/IHP130_CDC_GUIDE.md)** — Mandatory IHP 130nm (`ihp-sg13cmos5l`) CDC/RDC tapeout rules, `wbb4_cdc.sdc` guidance, backend pitfalls, and `wbb4_cdc_top` register map.
- **[`docs/VERIFICATION_METHODOLOGY.md`](docs/VERIFICATION_METHODOLOGY.md)** — Complete technical reference for all seven verification pillars (monitors, 5×5 handshake matrix, adversarial fault injection, Wishbone/CDC torture, Xilinx PC, formal/k-induction, and 2-stage Gate LEC).
- **[`docs/INTEGRATING_NEW_IP.md`](docs/INTEGRATING_NEW_IP.md)** — Step-by-step guide for adding new BusKit components (register slices, interconnects, CDCs, bus analyzers, bridges) and signing them off.
