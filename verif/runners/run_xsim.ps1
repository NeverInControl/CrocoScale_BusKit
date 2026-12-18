<#
.SYNOPSIS
  Portable Vivado xsim runner for CrocoScale_BusKit supporting multi-seed stress,
  optional AMD/Xilinx 160-rule axi_protocol_checker_v2_0_21_top sign-off
  (-UseXilinxPC), and Statement/Branch/Condition/Toggle coverage (-Coverage).

.EXAMPLE
  .\runners\run_xsim.ps1 -Top tb_vip_selftest -Files .\selftest\tb_vip_selftest.sv -UseXilinxPC -Coverage
#>
param(
    [Parameter(Mandatory = $true)]
    [string]$Top,

    [string[]]$Files = @(),
    [string]$Filelist = "",
    [string[]]$IncludeDirs = @(),
    [string[]]$Defines = @(),
    [string[]]$Seeds = @("C0C05CA1"),
    [string[]]$PlusArgs = @(),
    [switch]$UseXilinxPC,
    [switch]$Coverage,
    [string]$WorkDir = ""
)

$ErrorActionPreference = "Stop"

# Dynamically resolve Vivado installation (no hardcoded host paths)
$VivRoot = $env:XILINX_VIVADO
if (-not $VivRoot) {
    $xsimCmd = Get-Command xsim -ErrorAction SilentlyContinue
    if ($xsimCmd) {
        $VivRoot = Split-Path (Split-Path $xsimCmd.Source -Parent) -Parent
    } else {
        throw "Vivado not found on PATH and XILINX_VIVADO is not set."
    }
}
$env:PATH = "$VivRoot\bin;$env:PATH"

$RunnerDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$KitRoot   = Split-Path -Parent $RunnerDir
$RepoRoot  = Split-Path -Parent $KitRoot
$PkgDir    = Join-Path $KitRoot "pkg"
if (-not $WorkDir) {
    $WorkDir = Join-Path $KitRoot "build\xsim_$Top"
} else {
    $WorkDir = [System.IO.Path]::GetFullPath($WorkDir)
}

if (Test-Path $WorkDir) { Remove-Item -Recurse -Force $WorkDir }
New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null

# Collect kit library sources from filelists/buskit_vip.f
$KitFlist = Join-Path $KitRoot "filelists\buskit_vip.f"
$KitFiles = @()
foreach ($line in Get-Content $KitFlist) {
    $trim = $line.Trim()
    if ($trim -and -not $trim.StartsWith("#")) {
        $KitFiles += (Join-Path $KitRoot $trim)
    }
}

# Collect user files (explicit + optional filelist)
$UserFiles = @()
foreach ($f in $Files) {
    $UserFiles += (Resolve-Path $f).Path
}
if ($Filelist) {
    $flAbs  = (Resolve-Path $Filelist).Path
    $flBase = Split-Path -Parent $flAbs
    foreach ($line in Get-Content $flAbs) {
        $trim = $line.Trim()
        if ($trim -and -not $trim.StartsWith("#") -and -not $trim.StartsWith("//")) {
            if ([System.IO.Path]::IsPathRooted($trim)) {
                $UserFiles += $trim
            } elseif (Test-Path (Join-Path $flBase $trim)) {
                $UserFiles += (Resolve-Path (Join-Path $flBase $trim)).Path
            } else {
                $UserFiles += (Resolve-Path (Join-Path $RepoRoot $trim)).Path
            }
        }
    }
}

$XvlogArgs = @("-sv", "-i", $PkgDir)
foreach ($inc in $IncludeDirs) {
    $XvlogArgs += @("-i", (Resolve-Path $inc).Path)
}
foreach ($def in $Defines) {
    $XvlogArgs += @("-d", $def)
}

if ($UseXilinxPC) {
    $ScUtilInc = Join-Path $VivRoot "data\ip\xilinx\sc_util_v1_0\hdl\verilog"
    $ScUtilSv  = Join-Path $VivRoot "data\ip\xilinx\sc_util_v1_0\hdl\sc_util_v1_0_vl_rfs.sv"
    $XpcSv     = Join-Path $VivRoot "data\ip\xilinx\axi_protocol_checker_v2_0\hdl\axi_protocol_checker_v2_0_vl_rfs.sv"
    $XvlogArgs += @("-d", "USE_XILINX_PC", "-i", $ScUtilInc, $ScUtilSv, $XpcSv)
}

$XvlogArgs += $KitFiles + $UserFiles

Push-Location $WorkDir
try {
    Write-Host "=== [buskit_verif][xsim] Compiling $Top (XilinxPC=$UseXilinxPC, Coverage=$Coverage) ==="
    & xvlog @XvlogArgs
    if ($LASTEXITCODE -ne 0) { throw "xvlog failed for $Top" }

    $SnapName = "sim_$Top"
    if ($Coverage) {
        New-Item -ItemType Directory -Force -Path "covdb" | Out-Null
        # Relative -cov_db_dir avoids Vivado Windows backslash C-escaping bug
        & xelab -cc_type sbct -cov_db_name "db_$Top" -cov_db_dir covdb $Top -s $SnapName
    } else {
        & xelab -O3 -debug off $Top -s $SnapName
    }
    if ($LASTEXITCODE -ne 0) { throw "xelab failed for $Top" }

    $seedIdx = 1
    foreach ($seed in $Seeds) {
        Write-Host "=== [buskit_verif][xsim] Running $Top [Seed $seedIdx/$($Seeds.Count): $seed] ==="
        $paTokens = @("-testplusarg `"SEED=$seed`"")
        foreach ($pa in $PlusArgs) {
            $paTokens += "-testplusarg `"$pa`""
        }
        $cmdLine = "xsim $SnapName -R " + ($paTokens -join " ")
        $simLog  = Join-Path $WorkDir "xsim_seed_${seedIdx}.log"
        & cmd /c $cmdLine 2>&1 | Tee-Object -FilePath $simLog
        $xsimRc = $LASTEXITCODE
        $simTxt = Get-Content $simLog -Raw
        if (($xsimRc -ne 0) -or ($simTxt -match '\[FAIL\]|\[ERROR\]|Fatal:|ERROR\s*:\s*AXI_|ERROR:\s*\[XSIM')) {
            throw "xsim failed for $Top (SEED=$seed, rc=$xsimRc) - inspect $simLog"
        }
        $seedIdx++
    }

    if ($Coverage) {
        Write-Host "=== [buskit_verif][xcrg] Generating sbct Coverage Report ==="
        & xcrg -cov_db_dir covdb -cov_db_name "db_$Top" -report_dir cov_report
        if ($LASTEXITCODE -ne 0) { throw "xcrg failed for $Top" }

        $filesHtml = Join-Path $WorkDir "cov_report\codeCoverageReport\files.html"
        if (Test-Path $filesHtml) {
            Write-Host ""
            Write-Host "--- Per-File Code Coverage Summary (Statement / Branch / Condition / Toggle) ---"
            $raw = Get-Content $filesHtml -Raw
            $rows = [regex]::Matches($raw, "<tr[^>]*>(.*?)</tr>", "Singleline")
            foreach ($r in $rows) {
                $cells = [regex]::Matches($r.Groups[1].Value, "<td[^>]*>(.*?)</td>", "Singleline")
                if ($cells.Count -ge 10) {
                    $fpath = ([regex]::Replace($cells[1].Groups[1].Value, "<[^>]+>", "")).Trim()
                    $fname = Split-Path -Leaf $fpath
                    if ($fname -eq "File Path") { continue }
                    $stmt  = ([regex]::Replace($cells[4].Groups[1].Value, "<[^>]+>", "")).Trim()
                    $br    = ([regex]::Replace($cells[7].Groups[1].Value, "<[^>]+>", "")).Trim()
                    $cond  = ([regex]::Replace($cells[8].Groups[1].Value, "<[^>]+>", "")).Trim()
                    $tog   = ([regex]::Replace($cells[9].Groups[1].Value, "<[^>]+>", "")).Trim()
                    Write-Host ("  {0,-34} | Stmt: {1,7}% | Br: {2,7}% | Cond: {3,7}% | Tog: {4,7}%" -f $fname, $stmt, $br, $cond, $tog)
                }
            }
            Write-Host "HTML report: $filesHtml"
        }
    }

    Write-Host "[PASS] buskit_verif xsim run complete: $Top"
} finally {
    Pop-Location
}
