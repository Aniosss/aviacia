param(
    [string]$XPlanePythonDir = "D:\Program Files\XP\Resources\plugins\XPPython3"
)

$ErrorActionPreference = "Stop"
$baselineDir = Split-Path -Parent $MyInvocation.MyCommand.Path

if (-not (Test-Path -LiteralPath $XPlanePythonDir)) {
    throw "XPPython3 directory not found: $XPlanePythonDir"
}

$files = @(
    "plugin\PI_UUEE06C_A330_Spawn.py",
    "plugin\PI_UUEE06C_A330_Spawn.json",
    "plugin\PI_ISMPU_UDP_Bridge.py",
    "plugin\PI_ISMPU_UDP_Bridge.json"
)

foreach ($file in $files) {
    $source = Join-Path $baselineDir $file
    $target = Join-Path $XPlanePythonDir (Split-Path -Leaf $file)
    Copy-Item -LiteralPath $source -Destination $target -Force
    Write-Host "Restored $target"
}

Write-Host "Done. Restart X-Plane or reload XPPython3 scripts."
