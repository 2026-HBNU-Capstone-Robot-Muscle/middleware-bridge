param(
    [Parameter(Mandatory = $true)]
    [string]$Package,

    [Parameter(Mandatory = $true)]
    [string]$Executable,

    [int]$CameraIndex = -1,

    [string]$CameraBackend = 'dshow',

    [int]$CameraWidth = 1280,

    [int]$CameraHeight = 720,

    [string]$CameraFps = '30.0',
    [switch]$RealExecution,
    [string]$LeapSourceRoot,
    [string]$CalibrationFile,
    [string]$WristCalibration
)

$ErrorActionPreference = 'Stop'
$repositoryRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$overlaySetup = Join-Path $repositoryRoot '.colcon-win\install\local_setup.ps1'

if (-not (Test-Path -LiteralPath $overlaySetup)) {
    throw "ROS overlay를 찾을 수 없습니다: $overlaySetup"
}

Set-Location -LiteralPath $repositoryRoot
. $overlaySetup
$env:RCUTILS_COLORIZED_OUTPUT = '0'

$rosArgs = @()
if ($CameraIndex -ge 0) {
    $rosArgs = @('--ros-args', '-p', "camera_index:=$CameraIndex", '-p', "camera_backend:=$CameraBackend", '-p', "width:=$CameraWidth", '-p', "height:=$CameraHeight", '-p', "camera_fps:=$CameraFps")
}

if ($RealExecution) {
    $rosArgs = switch ($Package) {
        'leap_hand_control' { '--ros-args', '-p', 'hardware_enabled:=true', '-p', 'port:=COM6', '-p', "recorded_source_root:=$LeapSourceRoot" }
        'custom_hand_control' { '--ros-args', '-p', 'hardware_enabled:=true', '-p', 'allow_provisional:=true', '-p', "wrist_calibration:=$WristCalibration" }
        'cube_execution' { '--ros-args', '-p', 'real_execution_enabled:=true', '-p', "calibration_file:=$CalibrationFile" }
        default { throw "실물 실행 옵션을 지원하지 않는 노드입니다: $Package" }
    }
}

Write-Output "ROS 노드 시작: $Package / $Executable"
$overlayPrefix = Split-Path -Parent $overlaySetup
$entryScript = Join-Path $overlayPrefix "lib\$Package\$Executable-script.py"
if (Test-Path -LiteralPath $entryScript -PathType Leaf) {
    # Use the active Pixi interpreter to bypass the generated Windows launcher.
    & python -X utf8 $entryScript @rosArgs
}
else {
    & ros2 run $Package $Executable @rosArgs
}
exit $LASTEXITCODE
