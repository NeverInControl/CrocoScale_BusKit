/* ==============================================================================
   Package: axi_vip_pkg
   Description:
     SystemVerilog package wrapper exposing all CrocoScale_BusKit VIP constants, PRNG,
     AMBA §A3.4.1 / §A3.4.3 math, and burst generators for SV-2012 simulators
     (Vivado xsim, Verilator, Questa/VCS). For Icarus Verilog (-g2012), include
     pkg/axi_vip_funcs.svh directly inside modules/testbenches.
============================================================================== */

`timescale 1ns / 1ps

`ifndef __ICARUS__
package axi_vip_pkg;
    `include "axi_vip_funcs.svh"
endpackage
`endif
