@echo off
set "IDE=%ProgramFiles%\OpenMV IDE\bin\openmvide.exe"
if not exist "%IDE%" (
  echo Open OpenMV IDE and use File - Open to select 00__ACTIVE__OpenMV\00_preview.py
  pause
  exit /b 1
)
start "" "%IDE%" "%~dp000__ACTIVE__OpenMV\00_preview.py"
