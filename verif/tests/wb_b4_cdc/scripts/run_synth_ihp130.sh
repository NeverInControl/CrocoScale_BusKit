#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
LIB_PATH="${PDK_ROOT:-$HOME/.ciel/ihp-sg13/ihp-sg13cmos5l}/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib"
STAT_LOG="$(mktemp /tmp/wbb4_cdc_stat_XXXXXX.txt)"
trap 'rm -f "${STAT_LOG}"' EXIT

if ! command -v yosys >/dev/null 2>&1; then
    set +u
    [[ -f "$HOME/custom_functions/custom_functions.sh" ]] && source "$HOME/custom_functions/custom_functions.sh"
    command -v pyenv >/dev/null 2>&1 && pyenv Yosys >/dev/null 2>&1 || true
    set -u
fi

FLATTEN_OPT="-flatten"
if [[ "${1:-}" == "--no-flatten" ]]; then
    FLATTEN_OPT=""
fi

yosys -q -p "
    read_liberty -lib ${LIB_PATH};
    read_verilog -sv \
        ${REPO_ROOT}/rtl/common/cdc/cdc_gray_reg.sv \
        ${REPO_ROOT}/rtl/common/cdc/cdc_sync_2ff.sv \
        ${REPO_ROOT}/rtl/common/cdc/rst_sync_aasd.sv \
        ${REPO_ROOT}/rtl/common/cdc/cdc_reset_ctrlr.sv \
        ${REPO_ROOT}/rtl/common/cdc/cdc_fifo_gray_clearable.sv \
        ${REPO_ROOT}/rtl/wb_b4/cdc/wb_b4_cdc.sv \
        ${REPO_ROOT}/rtl/wb_b4/cdc/wbb4_cdc_test_regfile.sv \
        ${REPO_ROOT}/rtl/wb_b4/cdc/wbb4_cdc_top.sv;
    synth ${FLATTEN_OPT} -top wbb4_cdc_top;
    dfflibmap -liberty ${LIB_PATH};
    abc -liberty ${LIB_PATH};
    hilomap -hicell sg13cmos5l_tiehi L_HI -locell sg13cmos5l_tielo L_LO;
    opt_clean;
    check -assert;
    tee -o ${STAT_LOG} stat -liberty ${LIB_PATH};
"
cat "${STAT_LOG}"
