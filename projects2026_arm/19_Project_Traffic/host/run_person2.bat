@echo off
setlocal
pushd "%~dp0"
set "TEST_EXE=%TEMP%\traffic-person2-test-%RANDOM%.exe"

gcc -std=c11 -O2 -Wall -Wextra -Werror ^
  -Istubs -I..\..\_lib -I.. ^
  ..\app.c ..\ctrl.c stubs\sim.c stubs\ui.c test_person2.c ^
  -o "%TEST_EXE%"
if errorlevel 1 (
  popd
  exit /b 1
)

"%TEST_EXE%"
set "RESULT=%ERRORLEVEL%"
del "%TEST_EXE%"
popd
exit /b %RESULT%
