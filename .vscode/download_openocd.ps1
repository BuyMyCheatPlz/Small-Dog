$p = (Get-Location).Path.Replace('\', '/')
$elf = "$p/build/Debug/Robot_Myself.elf"
Write-Host "Flashing: $elf"
$result = openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c 'transport select swd' -c 'adapter speed 1800' -c init -c 'reset halt' -c "program {$elf} verify reset exit"
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Flash failed!"
    Read-Host "Press Enter"
    exit 1
}
Write-Host "[OK] Flash complete"
