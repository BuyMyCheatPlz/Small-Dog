@echo off
setlocal enabledelayedexpansion

set PROJECT_DIR=%~dp0
set PROJECT_DIR=!PROJECT_DIR:.vscode\=!
set ELF=%PROJECT_DIR%build\Debug\Robot_Myself.elf

if not exist "%ELF%" (
    echo [ERROR] Cannot find %ELF%, please build first
    pause
    exit /b 1
)

set "ELF_FWD=%ELF:\=/%"
echo Flashing: %ELF_FWD%

openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "transport select swd" -c "adapter speed 1800" -c "init" -c "reset halt" -c "program {%%ELF_FWD%%} verify reset exit"

if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] OpenOCD flash failed!
    pause
    exit /b 1
)

echo [OK] Flash complete

