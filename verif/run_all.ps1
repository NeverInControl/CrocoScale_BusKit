<#
.SYNOPSIS
  Unified Windows Vivado xsim regression runner for CrocoScale_BusKit.
  Runs VIP self-tests, starter templates, omnidirectional decouplers,
  adversarial watchdogs, full-bandwidth AXI <-> Wishbone bridges, and
  unified multi-clock Wishbone B4 CDC verification (with optional 160-rule
  AMD/Xilinx Protocol Checker and sbct code coverage).

.EXAMPLE
  .\verif\run_all.ps1
  .\verif\run_all.ps1 -Coverage -Seeds @("C0C05CA1","51C0DE99")
  .\verif\run_all.ps1 -Only bridges
#>
param(
    [switch]$NoXilinxPC,
    [switch]$Coverage,
    [string[]]$Seeds = @("C0C05CA1"),
    [string]$Only = ""
)

$ErrorActionPreference = "Stop"

$VerifDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = Split-Path -Parent $VerifDir
$Runner   = Join-Path $VerifDir "runners\run_xsim.ps1"

$UseXPC = -not $NoXilinxPC

$Suites = @(
    @{
        Name  = "tb_vip_selftest"
        Files = @("$VerifDir\selftest\tb_vip_selftest.sv")
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_axi4_dut_template"
        Files = @("$VerifDir\templates\tb_axi4_dut_template.sv")
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_axil_dut_template"
        Files = @("$VerifDir\templates\tb_axil_dut_template.sv")
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_axi4_cdc_template"
        Files = @("$VerifDir\templates\tb_axi4_cdc_template.sv")
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_axi4_crossbar_template"
        Files = @("$VerifDir\templates\tb_axi4_crossbar_template.sv")
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_decoupler_all_roles"
        Files = @(
            "$RepoRoot\rtl\common\security\pmp_math.sv",
            "$RepoRoot\rtl\axi4\decoupler\axi_decoupler.sv",
            "$RepoRoot\rtl\axil\decoupler\axil_decoupler.sv",
            "$RepoRoot\rtl\axi4\watchdog\axi_watchdog_master_monitor.sv",
            "$RepoRoot\rtl\axi4\watchdog\axi_watchdog_slave_monitor.sv",
            "$RepoRoot\rtl\axil\watchdog\axil_watchdog_master_monitor.sv",
            "$RepoRoot\rtl\axil\watchdog\axil_watchdog_slave_monitor.sv",
            "$VerifDir\tests\axi4\tb_decoupler_all_roles.sv"
        )
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_watchdogs_exhaustive"
        Files = @(
            "$RepoRoot\rtl\axi4\watchdog\axi_watchdog_master_monitor.sv",
            "$RepoRoot\rtl\axi4\watchdog\axi_watchdog_slave_monitor.sv",
            "$RepoRoot\rtl\axil\watchdog\axil_watchdog_master_monitor.sv",
            "$RepoRoot\rtl\axil\watchdog\axil_watchdog_slave_monitor.sv",
            "$VerifDir\tests\axi4\tb_watchdogs_exhaustive.sv"
        )
        XPC   = $false
    },
    @{
        Name  = "tb_bridges"
        Files = @(
            "$RepoRoot\rtl\bridges\axil_to_wb\bridge_soc_to_fabric_slave.sv",
            "$RepoRoot\rtl\bridges\axil_to_wb\axil_to_wb_bridge.sv",
            "$RepoRoot\rtl\bridges\wb_to_axi4\bridge_fabric_master_to_soc.sv",
            "$RepoRoot\rtl\bridges\wb_to_axi4\wb_to_axi4_bridge.sv",
            "$VerifDir\tests\bridges\tb_bridges.sv"
        )
        XPC   = $UseXPC
    },
    @{
        Name  = "tb_width64_and_overflow"
        Files = @(
            "$RepoRoot\rtl\common\security\pmp_math.sv",
            "$RepoRoot\rtl\axi4\decoupler\axi_decoupler.sv",
            "$RepoRoot\rtl\axil\decoupler\axil_decoupler.sv",
            "$RepoRoot\rtl\axi4\watchdog\axi_watchdog_master_monitor.sv",
            "$RepoRoot\rtl\axi4\watchdog\axi_watchdog_slave_monitor.sv",
            "$RepoRoot\rtl\axil\watchdog\axil_watchdog_master_monitor.sv",
            "$RepoRoot\rtl\axil\watchdog\axil_watchdog_slave_monitor.sv",
            "$RepoRoot\rtl\bridges\axil_to_wb\bridge_soc_to_fabric_slave.sv",
            "$RepoRoot\rtl\bridges\axil_to_wb\axil_to_wb_bridge.sv",
            "$RepoRoot\rtl\bridges\wb_to_axi4\bridge_fabric_master_to_soc.sv",
            "$RepoRoot\rtl\bridges\wb_to_axi4\wb_to_axi4_bridge.sv",
            "$VerifDir\tests\common\tb_width64_and_overflow.sv"
        )
        XPC   = $UseXPC
    },
    @{
        Name     = "tb_buskit_cdc_unified"
        Filelist = "$RepoRoot\filelists\wbb4_cdc_top.f"
        Files    = @("$VerifDir\tests\wb_b4_cdc\tb_buskit_cdc_unified.sv")
        XPC      = $false
    }
)

$Passed = 0
foreach ($s in $Suites) {
    if ($Only -and ($s.Name -notmatch $Only)) { continue }

    $ArgsHash = @{
        Top   = $s.Name
        Files = $s.Files
        Seeds = $Seeds
    }
    if ($s.ContainsKey("Filelist")) { $ArgsHash["Filelist"] = $s.Filelist }
    if ($s.XPC)      { $ArgsHash["UseXilinxPC"] = $true }
    if ($Coverage)   { $ArgsHash["Coverage"]    = $true }

    Write-Host ""
    Write-Host "======================================================================"
    Write-Host " Running xsim suite: $($s.Name) (XilinxPC=$($s.XPC), Coverage=$Coverage)"
    Write-Host "======================================================================"
    & $Runner @ArgsHash
    $Passed++
}

Write-Host ""
Write-Host "======================================================================"
Write-Host " [PASS] CrocoScale_BusKit xsim regression complete ($Passed suites)"
Write-Host "======================================================================"
