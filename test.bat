@echo off
setlocal EnableExtensions
setlocal DisableDelayedExpansion

rem ===========================================================================
rem  run.bat - CHIP-8 round-trip pipeline:
rem    1) disassembler :  ROM (.ch8)          ->  assembly (.asm)
rem    2) assembler    :  assembly (.asm)     ->  rebuilt ROM (.rebuilt.ch8)
rem    3) virtual m/c  :  runs the rebuilt ROM
rem
rem  If the round-trip program building fails, the VM still runs and uses the
rem  original ROM with a warning.
rem
rem  Usage: run.bat <path_to_ch8_file>
rem ===========================================================================

if "%~1"=="" (
    echo Usage: run.bat ^<path_to_ch8_file^>
    exit /b 1
)

set "ROM=%~1"
if not exist "%ROM%" (
    echo [error] ROM not found: "%ROM%"
    exit /b 1
)

set "DIS=%~dp0build\disassembler.exe"
set "ASM=%~dp0build\assembler.exe"
set "VM=%~dp0build\chip8_vm.exe"

for %%e in ("%DIS%" "%ASM%" "%VM%") do (
    if not exist %%~e (
        echo [error] missing executable: %%~e
        echo         Consider building all targets first:  cmake --build build
        exit /b 1
    )
)

set "BASE=%~dpn1"

echo [1/3] Disassembling "%ROM%" -^> "%BASE%.asm"
"%DIS%" "%ROM%" -o "%BASE%.asm"
if errorlevel 1 (
    echo [error] disassembler failed.
    exit /b 1
)

echo [2/3] Assembling "%BASE%.asm" -^> "%BASE%.rebuilt.ch8"
"%ASM%" "%BASE%.asm" -o "%BASE%.rebuilt.ch8"
if errorlevel 1 (
    echo [error] assembler failed.
    exit /b 1
)

echo [3/3] Running virtual machine...
if exist "%BASE%.rebuilt.ch8" (
    "%VM%" "%BASE%.rebuilt.ch8"
) else (
    echo [warn] rebuilt ROM not found; running the original.
    "%VM%" "%ROM%"
)

exit /b %errorlevel%