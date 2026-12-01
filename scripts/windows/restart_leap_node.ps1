$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
Set-Location -LiteralPath $root
$sessionPath = 'logs\gui-dryrun\session.json'
$mutex = [Threading.Mutex]::new($false, 'Local\MiddlewareBridgeGuiProcessUpdate')
$locked = $false

try {
    try { $locked = $mutex.WaitOne(0) }
    catch [Threading.AbandonedMutexException] { $locked = $true }
    if (-not $locked) { throw '프로세스 관리 작업이 이미 진행 중입니다.' }
    $session = Get-Content -LiteralPath $sessionPath -Raw | ConvertFrom-Json
    $isDryRun = $session.PSObject.Properties['real_execution'] -and $session.real_execution -ne $true
    if ($session.repository_root -ine $root -or $isDryRun) {
        throw '이 프로젝트의 실물 GUI 세션을 찾을 수 없습니다.'
    }
    $entry = @($session.processes | Where-Object name -eq 'leap_hand_dryrun')
    if ($entry.Count -ne 1) { throw 'GUI 세션에서 LEAP 프로세스를 식별할 수 없습니다.' }
    $entry = $entry[0]
    $old = Get-Process -Id ([int]$entry.process_id) -ErrorAction SilentlyContinue
    if ($old) {
        $expected = ([DateTimeOffset]::Parse($entry.started_at_utc)).UtcDateTime
        if ([Math]::Abs(($old.StartTime.ToUniversalTime() - $expected).TotalSeconds) -ge 5) {
            throw '세션에 기록된 LEAP 프로세스가 현재 PID와 일치하지 않습니다.'
        }
    } elseif ($session.real_execution -ne $true) {
        throw 'LEAP 프로세스가 이미 종료됐습니다. start.bat으로 실행한 실물 GUI 세션이 필요합니다.'
    }

    $pixi = (Get-Command pixi.exe -CommandType Application).Source
    . .\.colcon-win\install\local_setup.ps1
    $probe = 'scripts/windows/check_leap_restart.py'
    if ($old) {
        & $pixi run python -B $probe stopped | Out-Null
        if ($LASTEXITCODE -ne 0) {
            throw '기존 LEAP 작업자가 정지했는지 확인할 수 없습니다. ROS 상태를 확인하세요.'
        }
    } else {
        & $pixi run python -B $probe absent | Out-Null
        if ($LASTEXITCODE -ne 0) { throw '기존 LEAP ROS 노드가 아직 응답합니다.' }
    }
    & $pixi run python -B $probe torque_off --port COM6 | Out-Null
    if ($LASTEXITCODE -ne 0) {
        throw '모터 16개의 토크 OFF를 확인할 수 없습니다. 큐브를 받친 상태에서 LEAP 전원과 COM6 연결을 확인하세요.'
    }

    $source = if ($session.leap_source_root) { $session.leap_source_root } else { 'hardware\right_hand' }
    $source = (Resolve-Path -LiteralPath $source -Relative)
    if ($old) {
        $old.Refresh()
        if (-not $old.HasExited) {
            & taskkill.exe /PID $old.Id /T /F | Out-Null
            if ($LASTEXITCODE -ne 0) { throw '기존 LEAP 프로세스 종료에 실패했습니다.' }
        }
    }
    $logs = 'logs\gui-dryrun'
    $stamp = [DateTime]::UtcNow.ToString('yyyyMMdd_HHmmss_fff')
    $stdout = Join-Path $logs "leap_restart_$stamp.out.log"
    $stderr = Join-Path $logs "leap_restart_$stamp.err.log"
    $arguments = @('run', 'powershell.exe', '-NoProfile', '-ExecutionPolicy', 'Bypass',
        '-File', 'scripts\windows\run_ros_node.ps1', '-Package', 'leap_hand_control',
        '-Executable', 'leap_hand_primitive_server', '-RealExecution', '-LeapSourceRoot', ('"' + $source + '"'))
    $new = Start-Process -FilePath $pixi -ArgumentList $arguments -WorkingDirectory $root `
        -WindowStyle Hidden -RedirectStandardOutput $stdout -RedirectStandardError $stderr -PassThru
    $entry.process_id = $new.Id
    $entry.started_at_utc = $new.StartTime.ToUniversalTime().ToString('o')
    $tempPath = "$sessionPath.$PID.tmp"
    $session | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $tempPath -Encoding UTF8
    $backup = "$tempPath.backup"
    [IO.File]::Replace((Join-Path $root $tempPath), (Join-Path $root $sessionPath), (Join-Path $root $backup))
    Remove-Item -LiteralPath $backup -ErrorAction SilentlyContinue
    & $pixi run python -B $probe ready | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "LEAP 준비 상태를 확인하지 못했습니다. 로그 $stderr" }
    Write-Output 'LEAP Hand 준비 완료'
}
catch {
    Write-Output $_.Exception.Message
    exit 1
}
finally {
    if ($locked) { $mutex.ReleaseMutex() }
    $mutex.Dispose()
}
