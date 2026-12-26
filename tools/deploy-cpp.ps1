# A330 NAV+ deploy (native C++ plugin)
#
# Deploys cpp\build\dist\64\win.xpl to <aircraft>\plugins\A333NavPlus\64\win.xpl
# and moves the old xLua prototype out of the scanned tree so the two builds can
# never write the FD roll dataref at the same time.
#
#   deploy:  powershell -NoProfile -ExecutionPolicy Bypass -File tools\deploy-cpp.ps1
#   restore: powershell -NoProfile -ExecutionPolicy Bypass -File tools\deploy-cpp.ps1 -Restore
#
# X-Plane must be closed: plugins and xLua scripts are read only at load.

param(
    [string]$XPlane = "E:\SteamLibrary\steamapps\common\X-Plane 12",
    [string]$Aircraft = "Calibra A330-200",
    [switch]$Restore
)

$ErrorActionPreference = "Stop"
$work = Split-Path -Parent $PSScriptRoot
$acf  = Join-Path $XPlane "Aircraft\$Aircraft"
$pluginDst = Join-Path $acf "plugins\A333NavPlus"
$xls  = Join-Path $acf "plugins\xlua\scripts"
$luaLive = Join-Path $xls "A333.navplus"
$offRoot = Join-Path $acf "plugins\xlua\scripts.disabled"
$luaOff  = Join-Path $offRoot "A333.navplus"
$build = Join-Path $work "cpp\build\dist\64\win.xpl"

# A process object with no threads is a dead leftover (Windows has not reaped
# it yet); it holds no plugin or file handle and must not block a deploy.
if (Get-Process -Name X-Plane -ErrorAction SilentlyContinue |
        Where-Object { $_.Threads.Count -gt 0 }) {
    throw "X-Plane is running. Close it before deploying."
}

if ($Restore) {
    if (Test-Path $pluginDst) {
        Remove-Item $pluginDst -Recurse -Force
        Write-Host "Removed: $pluginDst"
    } else {
        Write-Host "Nothing to remove: $pluginDst"
    }
    if (Test-Path $luaOff) {
        New-Item -ItemType Directory -Force -Path $xls | Out-Null
        if (Test-Path $luaLive) {
            throw "Both $luaLive and $luaOff exist. Resolve by hand."
        }
        Move-Item $luaOff $luaLive
        Write-Host "Re-enabled xLua prototype: $luaLive"
    }
    return
}

if (-not (Test-Path $build)) {
    throw "Build missing: $build  (run: cmake --build `"$work\cpp\build`")"
}

$backupDir = Join-Path $work "backup"
New-Item -ItemType Directory -Force -Path $backupDir | Out-Null
$stamp = Get-Date -Format "yyyyMMdd_HHmmss"

# 1. Retire the xLua prototype: move it out of plugins\xlua\scripts so xLua does
#    not load a second LNAV writer.  Back it up first.
if (Test-Path $luaLive) {
    $zip = Join-Path $backupDir "xlua_A333.navplus_$stamp.zip"
    Compress-Archive -Path (Join-Path $luaLive "*") -DestinationPath $zip -Force
    Write-Host "Backup (Lua): $zip"

    New-Item -ItemType Directory -Force -Path $offRoot | Out-Null
    if (Test-Path $luaOff) { Remove-Item $luaOff -Recurse -Force }
    Move-Item $luaLive $luaOff
    Write-Host "Disabled xLua prototype: $luaOff"
} elseif (Test-Path $luaOff) {
    Write-Host "xLua prototype already disabled: $luaOff"
} else {
    Write-Host "No xLua prototype found (nothing to disable)."
}

# 2. Back up and replace the native plugin.
if (Test-Path $pluginDst) {
    $pzip = Join-Path $backupDir "plugin_A333NavPlus_$stamp.zip"
    Compress-Archive -Path (Join-Path $pluginDst "*") -DestinationPath $pzip -Force
    Write-Host "Backup (plugin): $pzip"
    Remove-Item $pluginDst -Recurse -Force
}

$dstDir = Join-Path $pluginDst "64"
New-Item -ItemType Directory -Force -Path $dstDir | Out-Null
Copy-Item $build (Join-Path $dstDir "win.xpl") -Force

# 3. Verify what is now installed.
$srcHash = (Get-FileHash $build -Algorithm SHA256).Hash
$dstFile = Join-Path $dstDir "win.xpl"
$dstHash = (Get-FileHash $dstFile -Algorithm SHA256).Hash

Write-Host ""
Write-Host "Source:   $build"
Write-Host "Deployed: $dstFile"
Write-Host ("  {0}  win.xpl" -f $srcHash)
if ($srcHash -ne $dstHash) { throw "Deployed hash does not match the build." }
Write-Host ""
Write-Host "Next X-Plane start: log at Output\A333NavPlus.log (check the '==== A330NAV+ build ... ====' header)."
