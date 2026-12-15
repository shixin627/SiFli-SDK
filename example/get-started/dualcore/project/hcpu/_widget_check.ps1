# Face widget check list on the real watch (bench build only: TP_LATENCY_BENCH 1 in
# pc_link.h; see tp_bench.c, command 'w'). The watch swipes its widget strip to the
# first check list card, taps it open, ticks and unticks row 0, and closes the page;
# this prints each step. Needs a check list card on the strip (make one with AI in
# the phone app) and the watch showing its face.
# usage: powershell -ExecutionPolicy Bypass -File _widget_check.ps1 [-StatusOnly] [-Rounds 1]
# Pure ASCII on purpose (Windows PowerShell 5.1 reads .ps1 as ANSI).
param([switch]$StatusOnly, [int]$Rounds = 1)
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
function Show($s) {
    '{0:HH:mm:ss} phase={1} page={2} opened={3} rows={4} row0 {5}->{6}->{7} toggles sent={8} closed={9} fail={10}' -f `
        (Get-Date), $s.wg, $s.wp, $s.wo, $s.wr, $s.w0, $s.w1, $s.w2, $s.ws, $s.wc, $s.wf
}

$s = Get-State
Show $s
$pass = 0
if (-not $StatusOnly) {
    for ($r = 1; $r -le $Rounds; $r++) {
        Send-Cmd 'w'
        $deadline = (Get-Date).AddSeconds(60)
        do { Start-Sleep -Seconds 2; $s = Get-State; Show $s } while ($s.wg -ne 11 -and $s.wg -ne 12 -and (Get-Date) -lt $deadline)
        $ok = $s.wg -eq 11 -and $s.wo -eq 1 -and $s.w1 -eq (1 - $s.w0) -and $s.w2 -eq $s.w0 -and $s.ws -eq 2 -and $s.wc -eq 1
        if ($ok) { $pass++; "round ${r}: PASS" } else { "round ${r}: FAIL" }
        Start-Sleep -Seconds 2
    }
    "passed $pass / $Rounds"
}
$svc.Dispose(); $dev.Dispose()
