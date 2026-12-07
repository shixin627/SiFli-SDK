# PC sim regression check - pass/fail, for the nightly CI and for local use.
#
# Usage (from anywhere):
#   _sim_regress.cmd              build the sim, then check
#   _sim_regress.cmd -nobuild     check the existing build_pc_hcpu\main.exe
#
# What it does:
#   1. Works out the OS flavor from build_pc_hcpu\rtconfig.h
#      (APP_WATCH_LITE_OS defined = "lite", otherwise "full").
#   2. Boots main.exe from a scratch dir (build_pc_hcpu\_regress), so every run
#      starts from an empty prefdb and the sim's own pc_console.log captures the
#      WHOLE console - nothing tracked in the repo gets touched.
#   3. Sends _sim_regress_<flavor>.txt (MSH commands, '#' = comment), then
#      list_apps + app_status.
#   4. Fails if: the sim died, the log shows a fault / assert / unknown command,
#      a "#expect <regex>" line of the script matches nothing in the log, the
#      registered apps differ from _sim_regress_<flavor>.apps, or the sim did
#      not end back on Main.
# A flavor without a .txt / .apps file still gets the boot + crash + Main check.
#
# Exit code: 0 = pass, 1 = fail. Summary goes to stdout and, under GitHub
# Actions, to $GITHUB_STEP_SUMMARY.

param([switch]$nobuild)

$ErrorActionPreference = 'Stop'
$proj = $PSScriptRoot
$bld  = Join-Path $proj 'build_pc_hcpu'
$exe  = Join-Path $bld 'main.exe'
$run  = Join-Path $bld '_regress'
$py = @($env:ENV_ROOT, 'C:\dev\env_latest', 'C:\dev\env') |
    Where-Object { $_ } |
    ForEach-Object { Join-Path $_ 'tools\python-3.11.9-amd64\python.exe' } |
    Where-Object { Test-Path $_ } |
    Select-Object -First 1
if (-not $py) { throw 'SiFli env python not found. Set ENV_ROOT to the env install dir.' }
$send = Join-Path $proj '_send_to_main.py'

$failures = New-Object System.Collections.Generic.List[string]
function Fail($msg) { $failures.Add($msg); Write-Host "[FAIL] $msg" -ForegroundColor Red }

function Stop-Sim {
    Get-Process -Name 'main' -ErrorAction SilentlyContinue | Stop-Process -Force
    Start-Sleep -Milliseconds 500
}

function Send-Cmd($line) {
    & $py $send "$line`r" | Out-Null
    Start-Sleep -Milliseconds 600
}

# ------------------------------------------------------------ build
Stop-Sim
if (-not $nobuild) {
    Write-Host '[build] _pc_build.cmd -j8' -ForegroundColor Cyan
    cmd /c "$proj\_pc_build.cmd -j8" 2>&1 | Out-Null
    # _pc_build.cmd always exits 0; the log is the truth.
    if (-not (Select-String -Path "$proj\_pc_build.log" -Pattern 'scons: done building targets' -Quiet)) {
        Get-Content "$proj\_pc_build.log" -Tail 30
        throw 'sim build failed (see _pc_build.log)'
    }
}
if (-not (Test-Path $exe)) { throw "no sim at $exe - build first" }

# ------------------------------------------------------------ flavor
$rtconfig = Join-Path $bld 'rtconfig.h'
$flavor = 'full'
if ((Test-Path $rtconfig) -and
    (Select-String -Path $rtconfig -Pattern '^#define APP_WATCH_LITE_OS\b' -Quiet)) {
    $flavor = 'lite'
}
$scriptFile = Join-Path $proj "_sim_regress_$flavor.txt"
$appsFile   = Join-Path $proj "_sim_regress_$flavor.apps"
Write-Host "[flavor] $flavor" -ForegroundColor Cyan

# ------------------------------------------------------------ run
if (Test-Path $run) { Remove-Item $run -Recurse -Force }
New-Item -ItemType Directory -Path $run | Out-Null
$p = Start-Process -FilePath $exe -WorkingDirectory $run -PassThru
Start-Sleep -Seconds 5
if ($p.HasExited) { Fail "sim died at boot (exit $($p.ExitCode))" }

$cmds = @()
$expects = @()
if (Test-Path $scriptFile) {
    $lines = Get-Content $scriptFile | ForEach-Object { $_.Trim() }
    $cmds = $lines | Where-Object { $_ -and -not $_.StartsWith('#') }
    # "#expect <regex>": the console log must match it somewhere.
    $expects = $lines | Where-Object { $_ -match '^#expect\s+' } |
               ForEach-Object { ($_ -replace '^#expect\s+', '').Trim() }
} else {
    Write-Host "[script] no $([IO.Path]::GetFileName($scriptFile)) - boot check only" -ForegroundColor Yellow
}
foreach ($c in $cmds) {
    if ($p.HasExited) { break }
    Write-Host "[send] $c"
    Send-Cmd $c
}
if (-not $p.HasExited) {
    Send-Cmd 'list_apps'
    Send-Cmd 'app_status'
    Start-Sleep -Seconds 2
}

$alive = -not $p.HasExited
if (-not $alive) { Fail "sim exited mid-run (exit $($p.ExitCode))" }
Stop-Sim

# ------------------------------------------------------------ checks
$logPath = Join-Path $run 'pc_console.log'
$log = if (Test-Path $logPath) { Get-Content $logPath -Encoding UTF8 } else { @() }
if ($log.Count -eq 0) { Fail 'empty console log' }

# Faults: RT_ASSERT prints "assertion failed", the fault handlers print
# "Hard Fault" / "hard fault", tshell prints "command not found" for an MSH
# command the build does not have (a stale script is a failing script).
$bad = $log | Select-String -Pattern 'assertion failed|hard ?fault|stack overflow|command not found|E/.*(crash|panic)' |
       Select-Object -First 10
foreach ($b in $bad) { Fail "log: $($b.Line.Trim())" }

foreach ($e in $expects) {
    if (-not ($log | Select-String -Pattern $e -Quiet)) { Fail "expected in log, not found: $e" }
}

# Registered apps: the lines after the LAST "builtin apps:" up to "(N apps)".
$start = -1
for ($i = $log.Count - 1; $i -ge 0; $i--) { if ($log[$i] -match '^builtin apps:') { $start = $i; break } }
$apps = @()
if ($start -ge 0) {
    for ($i = $start + 1; $i -lt $log.Count; $i++) {
        if ($log[$i] -match '^\((\d+) apps\)') { break }
        if ($log[$i] -match '^\s+(\S+)\s*$') { $apps += $Matches[1] }
    }
} elseif ($alive) { Fail 'list_apps printed nothing' }

if (Test-Path $appsFile) {
    $want = Get-Content $appsFile | ForEach-Object { $_.Trim() } |
            Where-Object { $_ -and -not $_.StartsWith('#') }
    $extra   = $apps | Where-Object { $want -notcontains $_ }
    $missing = $want | Where-Object { $apps -notcontains $_ }
    if ($extra)   { Fail "unexpected apps registered: $($extra -join ', ')" }
    if ($missing) { Fail "expected apps missing: $($missing -join ', ')" }
} else {
    Write-Host "[apps] no $([IO.Path]::GetFileName($appsFile)) - app list not checked" -ForegroundColor Yellow
}

# Ends on the watch face.
$status = $log | Select-String -Pattern "app_status: id='([^']*)'" | Select-Object -Last 1
if (-not $status) { if ($alive) { Fail 'app_status printed nothing' } }
elseif ($status.Matches[0].Groups[1].Value -ne 'Main') {
    Fail "ended on '$($status.Matches[0].Groups[1].Value)', not Main"
}

# ------------------------------------------------------------ report
$ok = $failures.Count -eq 0
$summary = @(
    "## PC sim regression ($flavor)",
    "- result: $(if ($ok) { 'PASS' } else { 'FAIL' })",
    "- commands sent: $($cmds.Count)",
    "- apps registered ($($apps.Count)): $($apps -join ', ')"
) + ($failures | ForEach-Object { "- $_" })
$summary | ForEach-Object { Write-Host $_ }
if ($env:GITHUB_STEP_SUMMARY) {
    $summary | Out-File -FilePath $env:GITHUB_STEP_SUMMARY -Append -Encoding utf8
}
Write-Host "[log] $logPath"
if ($ok) { exit 0 } else { exit 1 }
