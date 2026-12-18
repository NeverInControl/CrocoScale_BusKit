#!/usr/bin/env bash
# Unified Open-Source Verification Regression Runner for CrocoScale_BusKit
# Executes Icarus Verilog (-g2012), Formal BMC/Cover/k-Induction (Single & Multi-Clock),
# 2-Stage Unbounded ihp-sg13cmos5l Gate LEC, and full wbb4_cdc GLS/STA/SDC/Formal checks.
set -euo pipefail

VERIF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$VERIF_DIR/.." && pwd)"

RUN_SIM=0
RUN_FORMAL=0
RUN_LEC=0
RUN_CDC_FULL=0

if [[ $# -eq 0 ]]; then
    RUN_SIM=1; RUN_FORMAL=1; RUN_LEC=1; RUN_CDC_FULL=1
else
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --sim)      RUN_SIM=1; shift ;;
            --formal)   RUN_FORMAL=1; shift ;;
            --lec)      RUN_LEC=1; shift ;;
            --cdc-full) RUN_CDC_FULL=1; shift ;;
            --quick)    RUN_SIM=1; RUN_FORMAL=1; shift ;;
            --all)      RUN_SIM=1; RUN_FORMAL=1; RUN_LEC=1; RUN_CDC_FULL=1; shift ;;
            -h|--help)
                echo "Usage: $0 [--sim] [--formal] [--lec] [--cdc-full] [--quick] [--all]"
                exit 0
                ;;
            *)
                echo "Unknown option: $1"
                exit 1
                ;;
        esac
    done
fi

RUN_IVERILOG="$VERIF_DIR/runners/run_iverilog.sh"
RUN_FORMAL_SH="$VERIF_DIR/runners/run_formal.sh"
RUN_LEC_SH="$VERIF_DIR/runners/run_lec_gate.sh"

if [[ "$RUN_SIM" -eq 1 ]]; then
    echo "======================================================================"
    echo " [SUITE 1/4] Icarus Verilog (-g2012) Open-Source Simulation Suite"
    echo "======================================================================"

    bash "$RUN_IVERILOG" --top tb_vip_selftest \
        --files "$VERIF_DIR/selftest/tb_vip_selftest.sv"

    bash "$RUN_IVERILOG" --top tb_axi4_dut_template \
        --files "$VERIF_DIR/templates/tb_axi4_dut_template.sv"

    bash "$RUN_IVERILOG" --top tb_axil_dut_template \
        --files "$VERIF_DIR/templates/tb_axil_dut_template.sv"

    bash "$RUN_IVERILOG" --top tb_axi4_cdc_template \
        --files "$VERIF_DIR/templates/tb_axi4_cdc_template.sv"

    bash "$RUN_IVERILOG" --top tb_axi4_crossbar_template \
        --files "$VERIF_DIR/templates/tb_axi4_crossbar_template.sv"

    bash "$RUN_IVERILOG" --top tb_watchdogs_exhaustive \
        --files \
            "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_master_monitor.sv" \
            "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_slave_monitor.sv" \
            "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_master_monitor.sv" \
            "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_slave_monitor.sv" \
            "$VERIF_DIR/tests/axi4/tb_watchdogs_exhaustive.sv"

    bash "$RUN_IVERILOG" --top tb_bridges \
        --files \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/bridge_soc_to_fabric_slave.sv" \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/axil_to_wb_bridge.sv" \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv" \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/wb_to_axi4_bridge.sv" \
            "$VERIF_DIR/tests/bridges/tb_bridges.sv"

    bash "$RUN_IVERILOG" --top tb_width64_and_overflow \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv" \
            "$REPO_ROOT/rtl/axil/decoupler/axil_decoupler.sv" \
            "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_master_monitor.sv" \
            "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_slave_monitor.sv" \
            "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_master_monitor.sv" \
            "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_slave_monitor.sv" \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/bridge_soc_to_fabric_slave.sv" \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/axil_to_wb_bridge.sv" \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv" \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/wb_to_axi4_bridge.sv" \
            "$VERIF_DIR/tests/common/tb_width64_and_overflow.sv"

    bash "$RUN_IVERILOG" --top tb_buskit_cdc_unified \
        --files \
            "$REPO_ROOT/rtl/common/cdc/cdc_gray_reg.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_sync_2ff.sv" \
            "$REPO_ROOT/rtl/common/cdc/rst_sync_aasd.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_reset_ctrlr.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_fifo_gray_clearable.sv" \
            "$REPO_ROOT/rtl/wb_b4/cdc/wb_b4_cdc.sv" \
            "$REPO_ROOT/rtl/wb_b4/cdc/wbb4_cdc_test_regfile.sv" \
            "$REPO_ROOT/rtl/wb_b4/cdc/wbb4_cdc_top.sv" \
            "$VERIF_DIR/tests/wb_b4_cdc/tb_buskit_cdc_unified.sv"
fi

if [[ "$RUN_FORMAL" -eq 1 ]]; then
    echo "======================================================================"
    echo " [SUITE 2/4] Formal Verification (BMC, Cover & Unbounded k-Induction)"
    echo "======================================================================"

    bash "$RUN_FORMAL_SH" --top formal_pmp_math --mode bmc --depth 2 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$VERIF_DIR/tests/common/formal_pmp_math.sv"

    bash "$RUN_FORMAL_SH" --top f_axil_dec_01 --mode all --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axil/decoupler/axil_decoupler.sv" \
            "$VERIF_DIR/tests/axil/formal_axil_decoupler.sv"

    bash "$RUN_FORMAL_SH" --top f_axil_dec_10 --mode all --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axil/decoupler/axil_decoupler.sv" \
            "$VERIF_DIR/tests/axil/formal_axil_decoupler.sv"

    bash "$RUN_FORMAL_SH" --top f_axi4_dec_10 --mode bmc --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv" \
            "$VERIF_DIR/tests/axi4/formal_axi4_decoupler.sv"

    bash "$RUN_FORMAL_SH" --top f_axi4_dec_10 --mode cover --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv" \
            "$VERIF_DIR/tests/axi4/formal_axi4_decoupler.sv"

    bash "$RUN_FORMAL_SH" --top f_axi4_dec_01 --mode bmc --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv" \
            "$VERIF_DIR/tests/axi4/formal_axi4_decoupler.sv"

    bash "$RUN_FORMAL_SH" --top f_axi4_dec_01 --mode cover --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv" \
            "$VERIF_DIR/tests/axi4/formal_axi4_decoupler.sv"

    for wtop in f_wdog_axi4_m f_wdog_axi4_m_precommit f_wdog_axi4_s f_wdog_axil_s f_wdog_overflow; do
        bash "$RUN_FORMAL_SH" --top "$wtop" --mode all --depth 12 \
            --files \
                "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_master_monitor.sv" \
                "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_slave_monitor.sv" \
                "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_master_monitor.sv" \
                "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_slave_monitor.sv" \
                "$VERIF_DIR/tests/axi4/formal_watchdogs_biimp.sv"
    done

    bash "$RUN_FORMAL_SH" --top f_bridge_ctrl --mode all --depth 14 \
        --files \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/bridge_soc_to_fabric_slave.sv" \
            "$VERIF_DIR/tests/bridges/formal_bridges.sv"

    bash "$RUN_FORMAL_SH" --top f_bridge_dma --mode bmc --depth 14 \
        --files \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv" \
            "$VERIF_DIR/tests/bridges/formal_bridges.sv"

    bash "$RUN_FORMAL_SH" --top f_bridge_dma --mode cover --depth 14 \
        --files \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv" \
            "$VERIF_DIR/tests/bridges/formal_bridges.sv"

    bash "$RUN_FORMAL_SH" --top f_cdc_fifo_smoke --multiclock --mode bmc --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/cdc/cdc_gray_reg.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_sync_2ff.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_fifo_gray_clearable.sv" \
            "$VERIF_DIR/tests/wb_b4_cdc/formal_cdc_fifo.sv"

    bash "$RUN_FORMAL_SH" --top f_cdc_fifo_smoke --multiclock --mode cover --depth 14 \
        --files \
            "$REPO_ROOT/rtl/common/cdc/cdc_gray_reg.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_sync_2ff.sv" \
            "$REPO_ROOT/rtl/common/cdc/cdc_fifo_gray_clearable.sv" \
            "$VERIF_DIR/tests/wb_b4_cdc/formal_cdc_fifo.sv"
fi

if [[ "$RUN_LEC" -eq 1 ]]; then
    echo "======================================================================"
    echo " [SUITE 3/4] 2-Stage Unbounded ihp-sg13cmos5l RTL-to-Gate LEC + Lint"
    echo "======================================================================"

    bash "$RUN_LEC_SH" --top pmp_math \
        --files "$REPO_ROOT/rtl/common/security/pmp_math.sv"

    bash "$RUN_LEC_SH" --top axil_decoupler \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axil/decoupler/axil_decoupler.sv"

    bash "$RUN_LEC_SH" --top axi_decoupler \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv"

    bash "$RUN_LEC_SH" --top axi_decoupler \
        --params "-G UNTRUSTED_MASTER=0 -G UNTRUSTED_SLAVE=1" \
        --work "$VERIF_DIR/build/lec_axi_decoupler_01" \
        --files \
            "$REPO_ROOT/rtl/common/security/pmp_math.sv" \
            "$REPO_ROOT/rtl/axi4/decoupler/axi_decoupler.sv"

    bash "$RUN_LEC_SH" --top axi_watchdog_master_monitor \
        --files "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_master_monitor.sv"

    bash "$RUN_LEC_SH" --top axi_watchdog_slave_monitor \
        --files "$REPO_ROOT/rtl/axi4/watchdog/axi_watchdog_slave_monitor.sv"

    bash "$RUN_LEC_SH" --top axil_watchdog_master_monitor \
        --files "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_master_monitor.sv"

    bash "$RUN_LEC_SH" --top axil_watchdog_slave_monitor \
        --files "$REPO_ROOT/rtl/axil/watchdog/axil_watchdog_slave_monitor.sv"

    bash "$RUN_LEC_SH" --top bridge_soc_to_fabric_slave \
        --files "$REPO_ROOT/rtl/bridges/axil_to_wb/bridge_soc_to_fabric_slave.sv"

    bash "$RUN_LEC_SH" --top axil_to_wb_bridge \
        --files \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/bridge_soc_to_fabric_slave.sv" \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/axil_to_wb_bridge.sv"

    bash "$RUN_LEC_SH" --top bridge_fabric_master_to_soc \
        --files "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv"

    bash "$RUN_LEC_SH" --top wb_to_axi4_bridge \
        --files \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv" \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/wb_to_axi4_bridge.sv"

    bash "$RUN_LEC_SH" --top pmp_math \
        --params "-G ADDR_WIDTH=64 -G DATA_WIDTH=64" \
        --work "$VERIF_DIR/build/lec_pmp_math_64" \
        --files "$REPO_ROOT/rtl/common/security/pmp_math.sv"

    bash "$RUN_LEC_SH" --top axil_to_wb_bridge \
        --params "-G ADDR_WIDTH=64 -G DATA_WIDTH=64" \
        --work "$VERIF_DIR/build/lec_axil_to_wb_bridge_64" \
        --files \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/bridge_soc_to_fabric_slave.sv" \
            "$REPO_ROOT/rtl/bridges/axil_to_wb/axil_to_wb_bridge.sv"

    bash "$RUN_LEC_SH" --top wb_to_axi4_bridge \
        --params "-G ADDR_WIDTH=64 -G DATA_WIDTH=64" \
        --work "$VERIF_DIR/build/lec_wb_to_axi4_bridge_64" \
        --files \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/bridge_fabric_master_to_soc.sv" \
            "$REPO_ROOT/rtl/bridges/wb_to_axi4/wb_to_axi4_bridge.sv"
fi

if [[ "$RUN_CDC_FULL" -eq 1 ]]; then
    echo "======================================================================"
    echo " [SUITE 4/4] Wishbone B4 CDC Full Sign-Off (GLS + 3-Corner STA + Formal)"
    echo "======================================================================"
    bash "$VERIF_DIR/tests/wb_b4_cdc/scripts/run_all_checks.sh"
fi

echo "======================================================================"
echo " [PASS] All requested CrocoScale_BusKit verification suites PASSED"
echo "======================================================================"
