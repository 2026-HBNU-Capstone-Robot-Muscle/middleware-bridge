@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "scripts\windows\start_gui_dryrun.ps1" -RealExecution -LeapSourceRoot "hardware\right_hand" -CalibrationFile "src\control\cube_execution\config\hardware_calibration.example.json" -WristCalibration "src\control\custom_hand_control\config\primitive_calibration.local.json" %*
set "RC=%ERRORLEVEL%"
popd
if not "%RC%"=="0" (
  echo(
  echo GUI dry-run startup failed. Check the error above and logs\gui-dryrun.
  echo Exit code: %RC%
  echo(
  pause
  exit /b %RC%
)
echo(
pause
exit /b 0
