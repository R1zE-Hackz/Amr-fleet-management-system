@echo off
setlocal
set "WORLD=%~dp0..\hospital_amr_v58_three_amr_stress_test\hospital_amr_v54_3amr_dynamic_fleet\worlds\hospital_world_v25.wbt"
if not exist "%WORLD%" (
  echo ERROR: Webots world not found:
  echo %WORLD%
  pause
  exit /b 1
)
echo Opening Webots world:
echo %WORLD%
if defined WEBOTS_HOME (
  "%WEBOTS_HOME%\webots.exe" "%WORLD%"
) else (
  webots.exe "%WORLD%"
)
endlocal
