param(
    [ValidateSet('dry_run', 'mock', 'read_only', 'recorded')]
    [string]$Mode = 'dry_run',
    [string]$Port = '',
    [string]$SourceRoot = '',
    [switch]$EnableRecordedHardware,
    [switch]$FastGripTrial = $true
)

$ErrorActionPreference = 'Stop'
$repositoryRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$overlaySetup = Join-Path $repositoryRoot '.colcon-win\install\local_setup.ps1'
if (-not (Test-Path -LiteralPath $overlaySetup)) {
    throw "ROS overlay not found. Build the workspace first: $overlaySetup"
}
if ($Mode -eq 'read_only' -and [string]::IsNullOrWhiteSpace($Port)) {
    throw 'read_only requires an explicit -Port; the port depends on this PC.'
}
if ($Mode -eq 'recorded') {
    if (-not $EnableRecordedHardware) {
        throw 'recorded requires -EnableRecordedHardware. This mode can move motors after an explicit action request.'
    }
    if ([string]::IsNullOrWhiteSpace($SourceRoot)) {
        $SourceRoot = Join-Path $repositoryRoot 'hardware\right_hand'
    }
    $SourceRoot = (Resolve-Path -LiteralPath $SourceRoot).Path
}
Set-Location -LiteralPath $repositoryRoot
. $overlaySetup
$rosArguments = @('--ros-args', '-p', "backend_mode:=$Mode")
if ($Port) {
    $rosArguments += @('-p', "port:=$Port")
}
if ($Mode -eq 'recorded') {
    $rosArguments += @('-p', "recorded_source_root:=$SourceRoot", '-p', 'hardware_enabled:=true')
    $fastGrip = $FastGripTrial.IsPresent.ToString().ToLowerInvariant()
    $rosArguments += @('-p', "recorded_fast_grip_trial:=$fastGrip")
}
Write-Output "LEAP standard node mode=$Mode. Run only one LEAP action server and one serial owner."
$entryScript = Join-Path $repositoryRoot '.colcon-win\install\lib\leap_hand_control\leap_hand_primitive_server-script.py'
if (Test-Path -LiteralPath $entryScript -PathType Leaf) {
    & python -X utf8 $entryScript @rosArguments
}
else {
    & ros2 run leap_hand_control leap_hand_primitive_server @rosArguments
}
exit $LASTEXITCODE
