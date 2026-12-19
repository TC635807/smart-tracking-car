param(
    [ValidateSet("debug", "release")]
    [string]$Preset = "release",
    [switch]$Clean
)

$ErrorActionPreference = "Stop"
$ProjectDir = $PSScriptRoot
$BuildDir = Join-Path $ProjectDir "build\$Preset"

if ($Clean -and (Test-Path $BuildDir)) {
    Remove-Item -Recurse -Force $BuildDir
}

Push-Location $ProjectDir
try {
    cmake --preset $Preset
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    cmake --build --preset $Preset
    exit $LASTEXITCODE
} finally {
    Pop-Location
}
