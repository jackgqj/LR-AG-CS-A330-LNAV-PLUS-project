# A333 NAV+ deploy
# Copies src\A333.navplus into the aircraft xLua scripts tree.
# Backs up the whole scripts tree (zip + SHA256 manifest) before touching anything.
# The add-on only ADDS one script folder; no existing file or ACF is modified.

param(
    [string]$XPlane = "E:\SteamLibrary\steamapps\common\X-Plane 12",
    [string]$Aircraft = "Calibra A330-200"
)

$ErrorActionPreference = "Stop"
$work = Split-Path -Parent $PSScriptRoot
$src  = Join-Path $work "src\A333.navplus"
$acf  = Join-Path $XPlane "Aircraft\$Aircraft"
$tree = Join-Path $acf "plugins\xlua\scripts"
$dst  = Join-Path $tree "A333.navplus"
$stamp = Get-Date -Format "yyyyMMdd_HHmmss"

if (Get-Process -Name X-Plane -ErrorAction SilentlyContinue) {
    throw "X-Plane is running. Close it before deploying (xLua reads scripts only at load)."
}
if (-not (Test-Path $src)) { throw "Source folder missing: $src" }
if (-not (Test-Path $tree)) { throw "xLua scripts folder missing: $tree" }

$backupDir = Join-Path $work "backup"
New-Item -ItemType Directory -Force -Path $backupDir | Out-Null

# 1. Backup: zip the full scripts tree + SHA256 manifest
$zip = Join-Path $backupDir "xlua_scripts_$stamp.zip"
Compress-Archive -Path (Join-Path $tree "*") -DestinationPath $zip -Force
$manifest = Join-Path $backupDir "xlua_scripts_$stamp.sha256"
Get-ChildItem $tree -Recurse -File |
    ForEach-Object {
        $h = (Get-FileHash $_.FullName -Algorithm SHA256).Hash
        "{0}  {1}" -f $h, $_.FullName.Substring($tree.Length + 1)
    } | Set-Content -Path $manifest -Encoding UTF8

# 2. Deploy: replace only our own folder
if (Test-Path $dst) { Remove-Item $dst -Recurse -Force }
New-Item -ItemType Directory -Force -Path $dst | Out-Null
Copy-Item (Join-Path $src "*.lua") $dst -Force

# 3. Verify
Write-Host ""
Write-Host "Backup:   $zip"
Write-Host "Manifest: $manifest"
Write-Host "Deployed: $dst"
Get-ChildItem $dst -File | ForEach-Object {
    $h = (Get-FileHash $_.FullName -Algorithm SHA256).Hash
    Write-Host ("  {0}  {1}" -f $h, $_.Name)
}
Write-Host ""
Write-Host "Next X-Plane start: log at Output\A333NavPlus.log (fallback: Log.txt, prefix A333NAV+)."
