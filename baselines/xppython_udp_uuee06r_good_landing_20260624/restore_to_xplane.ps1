param(
    [string]$XPlaneRoot = "D:\Program Files\XP"
)

$ErrorActionPreference = "Stop"
$baselineRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$pluginRoot = Join-Path $baselineRoot "plugin"

$targetDirs = @(
    (Join-Path $XPlaneRoot "Resources\plugins\PythonPlugins"),
    (Join-Path $XPlaneRoot "Resources\plugins\XPPython3")
) | Where-Object { Test-Path -LiteralPath $_ }

if (-not $targetDirs) {
    throw "No XPPython plugin directories found under: $XPlaneRoot"
}

$files = @(
    "PI_UUEE06C_A330_Spawn.py",
    "PI_UUEE06C_A330_Spawn.json",
    "PI_ISMPU_UDP_Bridge.py",
    "PI_ISMPU_UDP_Bridge.json"
)

foreach ($targetDir in $targetDirs) {
    foreach ($file in $files) {
        Copy-Item -LiteralPath (Join-Path $pluginRoot $file) -Destination (Join-Path $targetDir $file) -Force
    }

    $cacheDir = Join-Path $targetDir "__pycache__"
    if (Test-Path -LiteralPath $cacheDir) {
        Get-ChildItem -LiteralPath $cacheDir -File |
            Where-Object { $_.Name -like "*UUEE06C*" -or $_.Name -like "*ISMPU*" } |
            Remove-Item -Force
    }
}

Write-Host "Restored UUEE 06R good landing baseline to:"
$targetDirs | ForEach-Object { Write-Host "  $_" }
Write-Host ""
Write-Host "Restart X-Plane or use Plugins > XPPython3 > Reload Scripts."
Write-Host "Expected menu marker: Spawn 12 NM / right offset / 160 kt (v160e-20260624)"

