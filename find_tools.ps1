# Shared helpers for the build/release chain: ONE place that knows where
# CPython 3.11/3.13 and Blender 5.x/4.2 live (probes and actionable errors
# instead of one machine's absolute paths), how the product version is read,
# and how a core package zip is verified.
# Dot-source it: `. (Join-Path $PSScriptRoot 'find_tools.ps1')`.
#
# Find-PythonFor: an explicit override wins (must exist), then the python.org
# per-user and per-machine installs, then the `py` launcher; throws with the
# install hint.
# Find-Blender: the newest `Blender <series>*` under either root (see there).
# Get-EdgyVersion: the `__version__` of cpp/edgy_manual_host.py, read by
# regex on the file text, never by import (repo root CLAUDE.md, plugin
# versioning) - the one source every zip name and every baked version uses.
# Test-CoreZip: re-expands a core package zip and asserts VERSION.txt, the
# two text files it must carry and - given the matching interpreter - the
# compiled-in __version__ of the shipped module. Trust nothing.

function Find-PythonFor([string]$explicit, [string]$dotVer) {
    if ($explicit) {
        if (-not (Test-Path $explicit)) { throw "explicit Python $dotVer not found: $explicit" }
        return $explicit
    }
    $xy = $dotVer -replace '\.', ''
    $candidates = @(
        (Join-Path $env:LOCALAPPDATA "Programs\Python\Python$xy\python.exe"),
        "C:\Program Files\Python$xy\python.exe")
    foreach ($exe in $candidates) { if (Test-Path $exe) { return $exe } }
    $pyCmd = Get-Command py -ErrorAction SilentlyContinue
    if ($pyCmd) {
        $viaLauncher = & py "-$dotVer" -c "import sys; print(sys.executable)" 2>$null
        if ($viaLauncher -and (Test-Path "$viaLauncher")) { return "$viaLauncher" }
    }
    throw "No CPython $dotVer found - install python.org $dotVer x64 (default options include the headers)"
}

function Find-Blender([string]$series) {
    # Two roots, same 'Blender <series>' folder naming in both. The second one
    # exists because Program Files needs elevation that a gate run does not
    # have: the 4.2 LTS FLOOR ships only as a portable zip in practice, so it
    # is unpacked to Q:\CODE\blender\Blender 4.2 next to the other local
    # tools (Ghidra, the SDKs) rather than installed. An installed copy still
    # wins - Program Files is searched first.
    $roots = @('C:\Program Files\Blender Foundation', 'Q:\CODE\blender')
    $hits = @(Get-ChildItem $roots -Directory -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -match ('^Blender ' + [regex]::Escape($series)) } |
        Sort-Object { [version](($_.Name -replace '^Blender ', '') + '.0') } -Descending)
    foreach ($h in $hits) {
        $exe = Join-Path $h.FullName 'blender.exe'
        if (Test-Path $exe) { return $exe }
    }
    throw "No Blender $series* installation under $($roots -join ' or ') - install the LTS this release is gated on"
}

function Get-EdgyVersion {
    $hostPy = Join-Path $PSScriptRoot 'edgy_manual_host.py'
    # The public GPL source export (cpp/export_core_public.py) carries this
    # script unmodified but not the C4D manual host, so there the version
    # comes from the VERSION.txt the export writes. Inside this repository
    # that file does not exist and edgy_manual_host.py stays the one source -
    # the fallback can never shadow it.
    if (-not (Test-Path $hostPy)) {
        $verTxt = Join-Path $PSScriptRoot 'VERSION.txt'
        if (Test-Path $verTxt) { return (Get-Content $verTxt -Raw).Trim([char]0xFEFF).Trim() }
    }
    $m = Select-String -Path $hostPy -Pattern '^__version__\s*=\s*"([^"]+)"' | Select-Object -First 1
    if (-not $m) { throw "could not read __version__ from $hostPy" }
    return $m.Matches[0].Groups[1].Value
}

function Test-CoreZip([string]$Zip, [string]$Version, [string]$PythonExe = '') {
    $name = Split-Path -Leaf $Zip
    $check = Join-Path $env:TEMP ("edgy_corecheck_" + [guid]::NewGuid().ToString('N'))
    try {
        Expand-Archive -Path $Zip -DestinationPath $check
        $vt = (Get-Content (Join-Path $check 'VERSION.txt') -Raw).Trim([char]0xFEFF).Trim()
        if ($vt -ne $Version) { throw ("{0}: VERSION.txt says '{1}', expected '{2}'" -f $name, $vt, $Version) }
        foreach ($f in @('THIRD-PARTY-LICENSES.txt', 'LICENSE.txt')) {
            if (-not (Test-Path (Join-Path $check $f))) { throw ("{0} misses {1}" -f $name, $f) }
        }
        if ($PythonExe) {
            $got = & $PythonExe -c "import sys; sys.path.insert(0, r'$check'); import edgy_core_py as m; print(m.__version__)"
            if ($got -ne $Version) { throw ("{0}: shipped __version__ '{1}' != '{2}'" -f $name, $got, $Version) }
        }
    } finally {
        Remove-Item -Recurse -Force $check -ErrorAction SilentlyContinue
    }
}

# Builds a shipping zip through cpp/make_zip.py instead of Compress-Archive,
# which writes no directory entries at all. The zip format stores no folders -
# an entry is just a name that happens to contain slashes - and one extractor
# in the delivery chain on macOS did not rebuild the tree from those names
# (2026-08-23, Raphael's Blender install: 44 loose files named "edgy\build.py").
# make_zip.py emits an entry per directory, marks the archive Unix-made, and
# verifies its own output. -IncludeRoot puts <Source> itself in as the single
# top-level folder; without it the CONTENTS of <Source> land at the zip root.
function New-EdgyZip([string]$Zip, [string]$Source, [switch]$IncludeRoot, [string]$PythonExe = 'python') {
    $argv = @((Join-Path $PSScriptRoot 'make_zip.py'), $Zip, $Source)
    if ($IncludeRoot) { $argv += '--include-root' }
    & $PythonExe @argv
    if ($LASTEXITCODE -ne 0) { throw ("make_zip.py failed for {0}" -f $Zip) }
}
