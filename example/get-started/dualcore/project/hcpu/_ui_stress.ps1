# Notification page pull-down stress + face tap (bench build only:
# TP_LATENCY_BENCH 1 in pc_link.h; see tp_bench.c, command 'u'). Prints the heap
# and the PSRAM image heap while the watch pulls the page down and up by itself.
# usage: powershell -ExecutionPolicy Bypass -File _ui_stress.ps1 [-StatusOnly] [-Rounds 1]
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
    '{0:HH:mm:ss} ui={1} cycle={2} opened={3} closed={4} tap={5} | heap used={6} max={7} | psram free={8} min={9} deferred max={10} | pc={11} mouse={12}' -f `
        (Get-Date), $s.ui, $s.uc, $s.uo, $s.ux, $s.tap, $s.hu, $s.hm, $s.pa, $s.pm, $s.df, $s.pc, $s.mm
}

$s = Get-State
Show $s
if (-not $StatusOnly) {
    for ($r = 1; $r -le $Rounds; $r++) {
        Send-Cmd 'u'
        $deadline = (Get-Date).AddSeconds(240)
        do { Start-Sleep -Seconds 5; $s = Get-State; Show $s } while ($s.ui -ne 0 -and (Get-Date) -lt $deadline)
        Send-Cmd 'x'
        Start-Sleep -Seconds 2
        Show (Get-State)
    }
}
$svc.Dispose(); $dev.Dispose()
