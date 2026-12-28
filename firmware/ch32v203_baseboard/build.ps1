# =============================================================================
# @file    build.ps1
# @brief   底板固件编译、链接、符号导出和可选烧录脚本
# @author  white
# @date    2026-12-28
# @version v1.0.0
# =============================================================================
param(
    [string]$MounRiver,
    [switch]$Flash
)
$ErrorActionPreference = 'Stop'

if (!$MounRiver) {
    $app = Get-ItemProperty 'HKLM:/SOFTWARE/WOW6432Node/Microsoft/Windows/CurrentVersion/Uninstall/MounRiverStudio2'
    $MounRiver = Split-Path $app.UninstallString.Trim('"')
}
$wch = Join-Path $MounRiver 'resources/app/resources/win32/components/WCH'
$bin = Join-Path $wch 'Toolchain/RISC-V Embedded GCC/bin'
$ocd = Join-Path $wch 'OpenOCD/OpenOCD/bin/openocd.exe'

$root  = $PSScriptRoot
$build = Join-Path $root 'build'
New-Item -ItemType Directory -Force -Path $build | Out-Null
$stem = Join-Path $build 'microduck_v1'

$incs = @(
    "-I$root/Core",
    "-I$root/Peripheral/inc",
    "-I$root/User",
    "-I$root/BSP",
    "-I$root/Drivers",
    "-I$root/App"
)

$flags = @(
    '-march=rv32imac', '-mabi=ilp32', '-Os', '-g3',
    '-ffunction-sections', '-fdata-sections', '-fno-strict-aliasing',
    '-Wall', '-Wextra'
) + $incs

$srcs = @(
    "$root/User/main.c",
    "$root/User/system_ch32v20x.c",
    "$root/User/ch32v20x_it.c",
    "$root/BSP/bsp_clock.c",
    "$root/BSP/bsp_tim.c",
    "$root/BSP/bsp_uart_servo.c",
    "$root/BSP/bsp_uart_pi.c",
    "$root/BSP/bsp_spi_imu.c",
    "$root/Drivers/drv_s288.c",
    "$root/Drivers/drv_icm42670p.c",
    "$root/App/app_control.c",
    "$root/App/app_pi_bridge.c",
    "$root/Core/startup_ch32v20x_D6.S"
)

$srcs += @('rcc', 'gpio', 'spi', 'usart', 'dma', 'misc') |
    ForEach-Object { "$root/Peripheral/src/ch32v20x_$_.c" }

Write-Host "[1/3] Compiling MicroDuck_Baseboard firmware (144 MHz HSE, 4 Mbps S288, 921600 bps Pi)..."
& "$bin/riscv-none-embed-gcc.exe" @flags @srcs -nostartfiles `
    "-T$root/Core/Link.ld" "-Wl,--gc-sections,-Map=$stem.map" -o "$stem.elf"
if ($LASTEXITCODE) { throw 'Firmware compile/link failed' }

& "$bin/riscv-none-embed-objcopy.exe" -O binary "$stem.elf" "$stem.bin"
if ($LASTEXITCODE) { throw 'Failed to export firmware binary' }

& "$bin/riscv-none-embed-size.exe" "$stem.elf"

Write-Host "[2/3] Exporting SWD symbol manifests..."
$symbol = & "$bin/riscv-none-embed-nm.exe" "$stem.elf" | Select-String '^[0-9a-fA-F]+ [Bb] imu_mailbox$'
if (!$symbol) { throw 'Missing imu_mailbox symbol' }
$address = ($symbol.Line -split ' ')[0]
Set-Content -LiteralPath "$stem.mailbox" -Value "0x$address" -Encoding ascii

& "$bin/riscv-none-embed-nm.exe" "$stem.elf" |
    Select-String ' (swd_servo_request|swd_servo_result|swd_servo_reply|swd_servo_raw|swd_servo_rx_length|swd_servo_rx_faults|swd_servo_status)$' |
    ForEach-Object { $_.Line } |
    Set-Content -LiteralPath "$stem.swd" -Encoding ascii

Write-Host "[3/3] Built $stem.bin | imu_mailbox=0x$address"

if ($Flash) {
    Write-Host "[FLASH] Programming & verifying via WCH-LinkE..."
    $binPosix = (Resolve-Path "$stem.bin").Path -replace '\\', '/'
    $cfgDir = Split-Path $ocd
    Push-Location $cfgDir
    try {
        & $ocd -f "wch-riscv.cfg" -c "init; halt; flash write_image erase $binPosix 0x00000000 bin; verify_image $binPosix 0x00000000 bin; reset run; shutdown"
        if ($LASTEXITCODE) { throw 'OpenOCD flash/verify failed' }
    } finally {
        Pop-Location
    }
    Write-Host "[FLASH] Verified OK!"
}
