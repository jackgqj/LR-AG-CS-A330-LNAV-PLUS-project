# A333 NAV+ log analyzer
# Summarises turn episodes and VNAV state from Output\A333NavPlus.log.
# Usage: .\tools\analyze.ps1 [-Log <path>] [-MinBank 5]

param(
    [string]$Log = "E:\SteamLibrary\steamapps\common\X-Plane 12\Output\A333NavPlus.log",
    [double]$MinBank = 5.0
)

if (-not (Test-Path $Log)) { throw "Log not found: $Log" }

function Read-Shared([string]$path) {
    $fs = [System.IO.File]::Open($path, [System.IO.FileMode]::Open, [System.IO.FileAccess]::Read, [System.IO.FileShare]::ReadWrite)
    $sr = New-Object System.IO.StreamReader($fs)
    $text = $sr.ReadToEnd()
    $sr.Close(); $fs.Close()
    return $text -split "`r?`n"
}

function Parse-KV([string]$s) {
    $h = @{}
    foreach ($part in ($s -split ',')) {
        $kv = $part -split '=', 2
        if ($kv.Count -eq 2) { $h[$kv[0]] = $kv[1] }
    }
    return $h
}

function Num($h, [string]$k, [double]$d = 0) {
    if ($h.ContainsKey($k)) {
        $v = 0.0
        if ([double]::TryParse($h[$k], [ref]$v)) { return $v }
    }
    return $d
}

$lines = Read-Shared $Log
$samples = @()
foreach ($ln in $lines) {
    if ($ln -match '^S,') { $samples += (Parse-KV $ln) }
}
if ($samples.Count -eq 0) { Write-Host "No S samples found."; return }

Write-Host ("samples: {0}, span: {1:N0} s" -f $samples.Count, (Num $samples[-1] 't'))

# --- turn episodes -----------------------------------------------------------
$turns = @()
$cur = $null
foreach ($h in $samples) {
    $bank = Num $h 'bank'
    if ([math]::Abs($bank) -ge $MinBank) {
        if (-not $cur) {
            $cur = [ordered]@{ t0 = (Num $h 't'); bankMax = 0.0; track0 = (Num $h 'trk'); gc0 = (Num $h 'gc'); xtkMax = 0.0; alt0 = (Num $h 'alt'); fdMax = 0.0; n = 0 }
        }
        $cur.n++
        $b = [math]::Abs($bank)
        if ($b -gt $cur.bankMax) { $cur.bankMax = $b }
        $f = [math]::Abs((Num $h 'fdR'))
        if ($f -gt $cur.fdMax) { $cur.fdMax = $f }
        $x = [math]::Abs((Num $h 'xdot') * (Num $h 'xnpd' 0.4))
        if ($x -gt $cur.xtkMax) { $cur.xtkMax = $x }
        $cur.t1 = (Num $h 't')
        $cur.track1 = (Num $h 'trk')
        $cur.gc1 = (Num $h 'gc')
        $cur.alt1 = (Num $h 'alt')
    } elseif ($cur) {
        $turns += $cur; $cur = $null
    }
}
if ($cur) { $turns += $cur }

Write-Host ""
Write-Host "=== turn episodes (|bank| >= $MinBank deg) ==="
foreach ($t in $turns) {
    $dur = $t.t1 - $t.t0
    if ($dur -lt 1.0) { continue }
    $trackChange = $t.track1 - $t.track0
    while ($trackChange -gt 180) { $trackChange -= 360 }
    while ($trackChange -lt -180) { $trackChange += 360 }
    Write-Host ("t={0,7:N1}..{1,7:N1} ({2,5:N1}s) bankMax={3,5:N1} fdMax={4,5:N1} trk {5,6:N1}->{6,6:N1} ({7,6:N1}) gc {8,6:N1}->{9,6:N1} xtkMax={10:N3} alt {11:N0}->{12:N0}" -f `
        $t.t0, $t.t1, $dur, $t.bankMax, $t.fdMax, $t.track0, $t.track1, $trackChange, $t.gc0, $t.gc1, $t.xtkMax, $t.alt0, $t.alt1)
}

# --- mode / phase lines ------------------------------------------------------
Write-Host ""
Write-Host "=== mode changes ==="
foreach ($ln in $lines) {
    if ($ln -match '^M,') { Write-Host $ln }
}

# --- VNAV summary ------------------------------------------------------------
$vnav = $samples | Where-Object { (Num $_ 'vn') -gt 0 }
if ($vnav.Count -gt 0) {
    $vs = $vnav | ForEach-Object { Num $_ 'vs' }
    $vtk = $vnav | ForEach-Object { Num $_ 'vtk' }
    $st = $vs | Measure-Object -Average -Minimum -Maximum
    $sk = $vtk | Measure-Object -Average -Minimum -Maximum
    Write-Host ""
    Write-Host ("=== VNAV path samples: {0} ===" -f $vnav.Count)
    Write-Host ("VS  avg {0:N0}  min {1:N0}  max {2:N0} fpm" -f $st.Average, $st.Minimum, $st.Maximum)
    Write-Host ("vtk avg {0:N0}  min {1:N0}  max {2:N0} ft" -f $sk.Average, $sk.Minimum, $sk.Maximum)
}
