@echo off
chcp 65001 >nul
setlocal

set PROJECT_DIR=%~dp0
set ELF=%PROJECT_DIR%build\Debug\Robot_Myself.elf

if not exist "%ELF%" (
    echo [错误] 找不到 %ELF%，请先编译
    pause
    exit /b 1
)

echo ===== 启动 OpenOCD GDB 服务器（后台）=====
start "OpenOCD" /B openocd ^
    -f interface/stlink.cfg ^
    -f target/stm32f4x.cfg ^
    -c "transport select swd" ^
    -c "adapter speed 1800" ^
    -c "init" ^
    -c "reset halt" ^
    -c "program %ELF% verify reset halt"

echo 等待 3 秒让 OpenOCD 启动...
ping -n 3 127.0.0.1 >nul

echo ===== 启动 GDB 调试 =====
echo 输入 continue 运行，Ctrl+C 中断，quit 退出
echo.
arm-none-eabi-gdb ^
    -ex "target remote localhost:3333" ^
    -ex "monitor reset halt" ^
    -ex "load" ^
    -ex "break main" ^
    -ex "continue" ^
    "%ELF%"

echo ===== 关闭 OpenOCD =====
taskkill /f /im openocd.exe >nul 2>&1

pause

