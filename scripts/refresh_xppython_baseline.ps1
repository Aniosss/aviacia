param(
    [string]$XPlaneRoot = "D:\Program Files\XP"
)

$ErrorActionPreference = "Stop"
$repoRoot = Split-Path -Parent $PSScriptRoot
$pluginSourceDir = Join-Path $repoRoot "plugin"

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
        Copy-Item -LiteralPath (Join-Path $pluginSourceDir $file) -Destination (Join-Path $targetDir $file) -Force
    }

    $cacheDir = Join-Path $targetDir "__pycache__"
    if (Test-Path -LiteralPath $cacheDir) {
        Get-ChildItem -LiteralPath $cacheDir -File |
            Where-Object { $_.Name -like "*UUEE06C*" -or $_.Name -like "*ISMPU*" } |
            Remove-Item -Force
    }
}

Write-Host "Refreshed XPPython baseline files in:"
$targetDirs | ForEach-Object { Write-Host "  $_" }

foreach ($targetDir in $targetDirs) {
    Get-Item -LiteralPath ($files | ForEach-Object { Join-Path $targetDir $_ }) |
        Select-Object FullName, Length, LastWriteTime
}

Write-Host ""
Write-Host "Apply the update without restarting X-Plane: python .\scripts\reload_xppython_scripts.py --execute"
$spawnSource = Join-Path $pluginSourceDir "PI_UUEE06C_A330_Spawn.py"
$versionMatch = Select-String -LiteralPath $spawnSource -Pattern '^PLUGIN_VERSION\s*=\s*"([^"]+)"' | Select-Object -First 1
$version = if ($versionMatch) { $versionMatch.Matches[0].Groups[1].Value } else { "unknown" }
Write-Host "Expected menu marker: Spawn 12 NM / right offset / 160 kt ($version)"
