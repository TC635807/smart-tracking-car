param(
    [ValidateSet("debug", "release")]
    [string]$Preset = "release",
    [switch]$NoBuild,
    [string]$OpenOCD = ""
)

$ErrorActionPreference = "Stop"
$ProjectDir = $PSScriptRoot

if (-not $NoBuild) {
    & (Join-Path $ProjectDir "build.ps1") -Preset $Preset
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if (-not $OpenOCD) {
    if (Test-Path "C:\Danpianji\openocd\xpack-openocd-0.12.0-7\bin\openocd.exe") {
        $OpenOCD = "C:\Danpianji\openocd\xpack-openocd-0.12.0-7\bin\openocd.exe"
    } else {
        $cmd = Get-Command openocd -ErrorAction SilentlyContinue
        if ($cmd) {
            $OpenOCD = $cmd.Source
        } else {
            throw "openocd.exe not found. Add OpenOCD to PATH or pass -OpenOCD <path>."
        }
    }
}

$RelElf = "build/$Preset/basic_car.elf"

Push-Location $ProjectDir
try {
    Write-Host "Flashing $RelElf with $OpenOCD ..."
    & $OpenOCD -f "openocd.cfg" -c "program $RelElf verify reset exit"
    exit $LASTEXITCODE
} finally {
    Pop-Location
}
