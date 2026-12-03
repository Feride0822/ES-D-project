@echo off
REM ============================================================================
REM  19_Project_Traffic\host - compile the pure-C half with the PC's gcc and
REM  run all verification tests.  Exit code 0 = every check passed.
REM ============================================================================
setlocal
cd /d "%~dp0"
gcc -std=c11 -O2 -Wall -Wextra -I.. -I..\..\_lib -o test_app.exe test_app.c ..\app.c ..\sim.c ..\ctrl.c ..\ui.c ..\health.c ..\..\_lib\oled.c
if errorlevel 1 exit /b 1
"%~dp0test_app.exe"
exit /b %errorlevel%
