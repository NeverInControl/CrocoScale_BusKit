# CrocoScale_BusKit Verification IP (VIP) — Master Library Filelist
# Paths are relative to the verif/ root directory.
# Add +incdir+<kit_root>/pkg (or -i <kit_root>/pkg) when compiling.

pkg/axi_vip_pkg.sv
monitors/axil_protocol_monitor.sv
monitors/axi4_protocol_monitor.sv
monitors/wb_protocol_monitor.sv
monitors/axi_scoreboard.sv
monitors/xilinx_pc_wrapper.sv
bfm/axil_master_bfm.sv
bfm/axil_slave_bfm.sv
bfm/axi4_master_bfm.sv
bfm/axi4_slave_bfm.sv
bfm/wb_master_bfm.sv
bfm/wb_slave_bfm.sv
cdc/cdc_clk_rst_gen.sv
