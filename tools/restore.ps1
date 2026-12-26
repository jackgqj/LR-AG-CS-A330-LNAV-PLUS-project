# A330 NAV+ restore
# Removes the native plugin, re-enables the xLua prototype that deploy-cpp.ps1
# parked in plugins\xlua\scripts.disabled, and verifies that no other file in
# the xLua scripts tree changed since the newest backup manifest.

param(
    [string]$XPlane = "E:\SteamLibrary\steamapps\common\X-Plane 12",
    [string]$Aircraft = "Calibra A330-200"
)

$ErrorActionPreference = "Stop"
$work = Split-Path -Parent $PSScriptRoot
$acf  = Join-Path $XPlane "Aircraft\$Aircraft"
$tree = Join-Path $acf "plugins\xlua\scripts"
$dst  = Join-Path $tree "A333.navplus"
$pluginDst = Join-Path $acf "plugins\A333NavPlus"
$luaOff = Join-Path $acf "plugins\xlua\scripts.disabled\A333.navplus"

if (Get-Process -Name X-Plane -ErrorAction SilentlyContinue) {
    throw "X-Plane is running. Close it before restoring."
}

if (Test-Path $pluginDst) {
    Remove-Item $pluginDst -Recurse -Force
    Write-Host "Removed: $pluginDst"
} else {
    Write-Host "Nothing to remove: $pluginDst"
}

if (Test-Path $luaOff) {
    New-Item -ItemType Directory -Force -Path $tree | Out-Null
    if (Test-Path $dst) { throw "Both $dst and $luaOff exist. Resolve by hand." }
    Move-Item $luaOff $dst
    Write-Host "Re-enabled xLua prototype: $dst"
} elseif (Test-Path $dst) {
    Write-Host "xLua prototype already in place: $dst"
} else {
    Write-Host "No xLua prototype to restore."
}

$manifest = Get-ChildItem (Join-Path $work "backup") -Filter "xlua_scripts_*.sha256" -File -ErrorAction SilentlyContinue |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1
if (-not $manifest) {
    Write-Host "No manifest found; cannot cross-check the other files."
    return
}

$bad = 0
Get-Content $manifest.FullName | ForEach-Object {
    $line = $_.Trim()
    if (-not $line) { return }
    $parts = $line -split "\s+", 2
    $want = $parts[0]
    $rel  = $parts[1]
    # Our own folder is an addition; it is not part of the pre-existing tree.
    if ($rel -like "A333.navplus\*") { return }
    $full = Join-Path $tree $rel
    if (-not (Test-Path $full)) {
        Write-Host "MISSING: $rel"
        $bad++
        return
    }
    $got = (Get-FileHash $full -Algorithm SHA256).Hash
    if ($got -ne $want) {
        Write-Host "CHANGED: $rel"
        $bad++
    }
}
if ($bad -eq 0) {
    Write-Host "Verify: all pre-existing xLua files match the manifest."
} else {
    Write-Host "Verify: $bad difference(s) against $($manifest.Name)"
}
