# Touchpad / computer-link test driven from the computer (bench build only:
# TP_LATENCY_BENCH 1 in pc_link.h). Talks to the watch's diagnostic GATT
# service over the existing BLE link (Windows WinRT, nothing to install):
#   read 2200  = state JSON (link interval, mouse mode, IMU subscription, ...)
#   write 2100 = 'g' run the synthetic finger (swipe up + 10 strokes),
#                'x' leave the touchpad
# and samples the cursor at ~1 kHz while the watch moves it.
#
# usage: powershell -ExecutionPolicy Bypass -File _tp_diag.ps1 [-Steps status|run|full]
#   status  one state read
#   run     state, 'g', poll until the run is over, cursor stats
#   full    run + 'x' + check that IMU / mouse mode turn off + a second run
# Pure ASCII on purpose (Windows PowerShell 5.1 reads .ps1 as ANSI).
param([ValidateSet('status', 'run', 'full')][string]$Steps = 'full')
$ErrorActionPreference = 'Stop'

Add-Type -AssemblyName System.Runtime.WindowsRuntime
$null = [Windows.Devices.Bluetooth.BluetoothLEDevice, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Bluetooth.GenericAttributeProfile.GattDeviceService, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Bluetooth.GenericAttributeProfile.GattCharacteristic, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Bluetooth.GenericAttributeProfile.GattReadResult, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Bluetooth.GenericAttributeProfile.GattCharacteristicsResult, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Bluetooth.GenericAttributeProfile.GattDeviceServicesResult, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Bluetooth.GenericAttributeProfile.GattCommunicationStatus, Windows.Devices.Bluetooth, ContentType = WindowsRuntime]
$null = [Windows.Devices.Enumeration.DeviceInformation, Windows.Devices.Enumeration, ContentType = WindowsRuntime]

$asTask = ([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {
        $_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and
        $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncOperation`1' })[0]
function Await($op, [Type]$t) {
    $task = $asTask.MakeGenericMethod($t).Invoke($null, @($op))
    if (-not $task.Wait(10000)) { throw 'BLE call timed out' }
    $task.Result
}
# IBuffer <-> byte[]: PowerShell cannot bind a WinRT IBuffer to a typed .NET
# parameter, reflection's Invoke can.
$bufExt = [System.Runtime.InteropServices.WindowsRuntime.WindowsRuntimeBufferExtensions]
$toArray = $bufExt.GetMethods() | Where-Object { $_.Name -eq 'ToArray' -and $_.GetParameters().Count -eq 1 } | Select-Object -First 1
function First($vec) { foreach ($x in $vec) { return $x }; $null }

# Cursor sampler on its own thread (GetCursorPos at ~1 kHz, record changes).
Add-Type -TypeDefinition @"
using System; using System.Collections.Generic; using System.Diagnostics;
using System.Runtime.InteropServices; using System.Threading;
public static class CurSampler {
    [StructLayout(LayoutKind.Sequential)] struct PT { public int X, Y; }
    [DllImport("user32.dll")] static extern bool GetCursorPos(out PT p);
    [DllImport("winmm.dll")] static extern uint timeBeginPeriod(uint p);
    public static List<double[]> Samples = new List<double[]>();
    static volatile bool run; static Thread th; public static Stopwatch Sw = Stopwatch.StartNew();
    public static void Start() {
        timeBeginPeriod(1); run = true; lock (Samples) Samples.Clear();
        th = new Thread(() => { PT last = new PT { X = int.MinValue };
            while (run) { PT p; GetCursorPos(out p);
                if (p.X != last.X || p.Y != last.Y) { lock (Samples) Samples.Add(new double[] { Sw.Elapsed.TotalMilliseconds, p.X, p.Y }); last = p; }
                Thread.Sleep(1); } });
        th.IsBackground = true; th.Start();
    }
    public static double[][] Stop() { run = false; th.Join(); lock (Samples) return Samples.ToArray(); }
}
"@

$sel = [Windows.Devices.Bluetooth.BluetoothLEDevice]::GetDeviceSelectorFromPairingState($true)
$infos = Await ([Windows.Devices.Enumeration.DeviceInformation]::FindAllAsync($sel)) ([Windows.Devices.Enumeration.DeviceInformationCollection])
$info = $infos | Where-Object { $_.Name -like '*Skaiwalk*' } | Select-Object -First 1
if (-not $info) { throw 'no paired Skaiwalk BLE device on this computer' }
$dev = Await ([Windows.Devices.Bluetooth.BluetoothLEDevice]::FromIdAsync($info.Id)) ([Windows.Devices.Bluetooth.BluetoothLEDevice])
"device: $($dev.Name) $($dev.ConnectionStatus)"

$mode = [Windows.Devices.Bluetooth.BluetoothCacheMode]::Uncached
$sr = Await ($dev.GetGattServicesForUuidAsync([Guid]'00004350-0000-2000-454c-42494c464953', $mode)) ([Windows.Devices.Bluetooth.GenericAttributeProfile.GattDeviceServicesResult])
$svc = First $sr.Services
if (-not $svc) { throw "diagnostic service not found ($($sr.Status)) - is this a TP_LATENCY_BENCH 1 build?" }
$wr = First (Await ($svc.GetCharacteristicsForUuidAsync([Guid]'00004350-0000-2100-454c-42494c464953', $mode)) ([Windows.Devices.Bluetooth.GenericAttributeProfile.GattCharacteristicsResult])).Characteristics
$rd = First (Await ($svc.GetCharacteristicsForUuidAsync([Guid]'00004350-0000-2200-454c-42494c464953', $mode)) ([Windows.Devices.Bluetooth.GenericAttributeProfile.GattCharacteristicsResult])).Characteristics
if (-not $wr -or -not $rd) { throw 'diagnostic characteristics missing' }

function Get-State {
    $r = Await ($rd.ReadValueAsync($mode)) ([Windows.Devices.Bluetooth.GenericAttributeProfile.GattReadResult])
    if ($r.Status -ne 'Success' -or -not $r.Value) { throw "read failed: $($r.Status)" }
    $b = $script:toArray.Invoke($null, @($r.Value))
    [Text.Encoding]::ASCII.GetString($b) | ConvertFrom-Json
}
function Send-Cmd([char]$c) {
    $buf = [System.Runtime.InteropServices.WindowsRuntime.WindowsRuntimeBufferExtensions]::AsBuffer([byte[]]@([byte]$c))
    $s = Await ($wr.WriteValueAsync($buf)) ([Windows.Devices.Bluetooth.GenericAttributeProfile.GattCommunicationStatus])
    if ($s -ne 'Success') { throw "write '$c' failed: $s" }
}
function Show($tag, $s) {
    $ms = { param($u) '{0:0.00}' -f ($u * 1.25) }
    '{0,-12} pc={1} interval={2}ms lat={3} max={4}ms upd={5} | mouse={6} imu={7} demand={8} | runs={9} moves={10} txfull={11} | phone={12} interval={13}ms lat={14} perf={15} tx={16}B rx={17}B' -f `
        $tag, $s.pc, (& $ms $s.iv), $s.lat, (& $ms $s.max), $s.upd, $s.mm, $s.imu, $s.dem, $s.runs, $s.mv, $s.full, $s.p, (& $ms $s.piv), $s.plat, $s.perf, $s.ptx, $s.prx
}

$fails = New-Object System.Collections.Generic.List[string]
function Check($ok, $what) { if ($ok) { "  PASS $what" } else { "  FAIL $what"; $script:fails.Add($what) } }

function Invoke-Run($label) {
    $before = Get-State
    Show "$label before" $before
    [CurSampler]::Start()
    $t0 = [CurSampler]::Sw.Elapsed.TotalMilliseconds
    Send-Cmd 'g'
    $seenMouse = $false; $seenImu = $false; $deadline = (Get-Date).AddSeconds(40)
    do {
        Start-Sleep -Milliseconds 500
        $s = Get-State
        if ($s.mm -eq 1) { $seenMouse = $true }
        if ($s.imu -eq 1) { $seenImu = $true }
    } while ($s.runs -eq $before.runs -and (Get-Date) -lt $deadline)
    $cur = [CurSampler]::Stop()
    Show "$label after" $s
    $secs = [Math]::Max(0.1, ([CurSampler]::Sw.Elapsed.TotalMilliseconds - $t0) / 1000)
    '  phone link during the run: tx {0} B, rx {1} B ({2:0} B/s), interval {3:0.00} ms, perf {4}' -f `
        ($s.ptx - $before.ptx), ($s.prx - $before.prx), (($s.ptx - $before.ptx + $s.prx - $before.prx) / $secs), ($s.piv * 1.25), $s.perf
    Check ($s.runs -gt $before.runs) 'run finished'
    Check $seenMouse 'touchpad (mouse mode) opened'
    Check $seenImu 'accelerometer subscribed while in the touchpad'
    Check ($s.dem -ne 0) 'IMU demand bit set while in the touchpad'
    Check ($s.iv -gt 0 -and $s.iv -le 12) 'computer link at <= 15 ms'
    Check (($s.full - $before.full) -eq 0) 'no HID moves hit a full TX queue'

    # Cursor: split into bursts at >300 ms of stillness; gaps inside bursts.
    $pts = @($cur | Where-Object { $_[0] -ge $t0 })
    $bursts = @(); $cb = @()
    for ($i = 0; $i -lt $pts.Count; $i++) {
        if ($cb.Count -gt 0 -and ($pts[$i][0] - $cb[-1][0]) -gt 300) { $bursts += , $cb; $cb = @() }
        $cb += , $pts[$i]
    }
    if ($cb.Count) { $bursts += , $cb }
    $bursts = @($bursts | Where-Object { $_.Count -ge 5 })
    $gaps = @()
    foreach ($b in $bursts) { for ($i = 1; $i -lt $b.Count; $i++) { $gaps += $b[$i][0] - $b[$i - 1][0] } }
    if ($gaps.Count -gt 0) {
        $sorted = $gaps | Sort-Object
        $med = $sorted[[int][Math]::Floor($sorted.Count / 2)]
        $p95 = $sorted[[int][Math]::Floor($sorted.Count * 0.95)]
        $big = @($gaps | Where-Object { $_ -gt 50 }).Count
        '  cursor: {0} bursts, update gap median {1:0.0} / p95 {2:0.0} / max {3:0.0} ms, gaps>50ms {4}/{5}' -f `
            $bursts.Count, $med, $p95, ($sorted[-1]), $big, $gaps.Count
        Check ($bursts.Count -ge 10) 'cursor moved on every stroke'
        Check ($big -eq 0) 'no cursor gap over 50 ms'
    }
    else { Check $false 'cursor moved (is the watch this computer''s BLE mouse?)' }
}

$s = Get-State
Show 'now' $s
if ($Steps -eq 'status') { $svc.Dispose(); $dev.Dispose(); return }
# Right after a watch reboot the computer link is up before the watch has told
# it apart from the phone (pc=-1); a run started then would begin late.
$deadline = (Get-Date).AddSeconds(30)
while ($s.pc -lt 0 -and (Get-Date) -lt $deadline) { Start-Sleep -Milliseconds 500; $s = Get-State }
if ($s.pc -lt 0) { throw 'the watch does not see a computer link' }
Show 'ready' $s
if ($false) { $svc.Dispose(); $dev.Dispose(); return }

if ($s.mm -eq 1) { Send-Cmd 'x'; Start-Sleep -Milliseconds 1500; $s = Get-State; Show 'reset' $s }
'idle (watch face, screen on):'
Check ($s.mm -eq 0) 'not in the touchpad'
Check ($s.imu -eq 0 -and $s.dem -eq 0) 'accelerometer NOT subscribed outside the touchpad'

'run 1:'
Invoke-Run 'run1'

if ($Steps -eq 'full') {
    'leave the touchpad:'
    Send-Cmd 'x'
    Start-Sleep -Milliseconds 1500
    $s = Get-State
    Show 'left' $s
    Check ($s.mm -eq 0) 'touchpad closed'
    Check ($s.imu -eq 0 -and $s.dem -eq 0) 'accelerometer unsubscribed after leaving'
    'run 2 (re-entry):'
    Invoke-Run 'run2'
    Send-Cmd 'x'
}

$svc.Dispose(); $dev.Dispose()
if ($fails.Count) { "RESULT: FAIL ($($fails.Count)): $($fails -join '; ')"; exit 1 } else { 'RESULT: PASS' }
