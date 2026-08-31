# Builds the host-neutral core (edgy_core.cpp, edgy_break_geo.cpp, edgy_cache.cpp, edgy_fracture.cpp) with NO
# Cinema 4D SDK on the include path, via cpp/core_standalone/CMakeLists.txt -
# and the same source tree as a compiled Python extension (edgy_core_py)
# next to it.
#
# The static library is a proof, not a product: it is never shipped and never
# linked into anything - it succeeding is the whole point, because a compiler
# that never sees c4d.h is the only thing that can prove the core does not need
# it. cpp/tests/check_core_neutral.py is the cheap static half of the same
# check; this is the half that catches what a regex cannot.
# The Python module IS meant to run: it is what the nanobind arc's
# cross-host parity A/B will call into.
#
# Runs as the last step of cpp/build_edgy.ps1 -Gen all, and standalone for
# iteration.
#
# -PythonExe overrides the interpreter used to build edgy_core_py (default:
# CPython 3.13 via find_tools.ps1). Each interpreter gets its own build
# subdirectory (cpp/build/core_standalone_<tag>) because CMake caches the
# Python it was configured with - reusing one dir across interpreters would
# need a cache clear rather than just re-running configure.
param(
    [string]$PlatformToolset = "v143",
    [string]$PythonExe = ""
)
$ErrorActionPreference = "Stop"
$cppRoot = $PSScriptRoot

# The static-CRT tree, which is what core_standalone/CMakeLists.txt consumes
# (see its CMAKE_MSVC_RUNTIME_LIBRARY comment) - not the /MD tree the C4D
# plugin links.
$tbbInclude = Join-Path $cppRoot "manifold\build_mt\_deps\tbb-src\include"
if (-not (Test-Path (Join-Path $tbbInclude "tbb\parallel_for.h"))) {
    throw "TBB headers not found at $tbbInclude - run cpp\setup_deps.ps1 first"
}

$cmake = Get-Command cmake -ErrorAction SilentlyContinue
if (-not $cmake) { throw "cmake not found on PATH - install CMake" }

# A missing Python is BLOCKED for the module target, not for this script: the
# static-lib neutrality proof (edgy_core) needs no Python at all, and
# CMakeLists.txt's own Python_FOUND guard skips edgy_core_py gracefully when
# none is found - so this script degrades to a warning instead of throwing,
# and only fails hard if Python WAS found but the module still did not build.
#
# -PythonExe takes an explicit interpreter (e.g. cp311 for Blender 4.2); the
# default is CPython 3.13 via find_tools.ps1's Find-PythonFor (Blender 5.1+).
# Every interpreter builds into its own build\core_standalone_cp3XX directory,
# so switching interpreters never hits CMake's cached-Python trap.
. (Join-Path $cppRoot 'find_tools.ps1')
# $pyExe, not $pythonExe: PowerShell variable names are case-insensitive, so
# a local $pythonExe IS the -PythonExe parameter (clearing it here once made
# every explicit -PythonExe build the default 3.13 module instead).
$pyExe = ''
if ($PythonExe) {
    $pyExe = Find-PythonFor $PythonExe ''
} else {
    try { $pyExe = Find-PythonFor '' '3.13' }
    catch { Write-Warning "$_ - continuing with the static-lib proof only, edgy_core_py is not built." }
}
$buildDirName = "core_standalone"
$pythonArgs = @()
if ($pyExe) {
    $verTag = & $pyExe -c "import sys; print('cp%d%d' % sys.version_info[:2])" 2>$null
    if (-not $verTag) { throw "Python ($pyExe) failed to run" }
    $buildDirName = "core_standalone_$verTag"
    Write-Host "standalone core: using Python $pyExe ($verTag)"
    # The product version, baked into edgy_core_py.__version__ (Get-EdgyVersion:
    # regex on the file text, never import).
    $pythonArgs = @("-DPython_EXECUTABLE=$pyExe", "-DEDGY_CORE_VERSION=$(Get-EdgyVersion)")
}

$srcDir = Join-Path $cppRoot "core_standalone"
$buildDir = Join-Path $cppRoot "build\$buildDirName"

& cmake -S $srcDir -B $buildDir -G "Visual Studio 17 2022" -T $PlatformToolset @pythonArgs
if ($LASTEXITCODE -ne 0) { throw "cmake configure failed for the standalone core with exit code $LASTEXITCODE" }

& cmake --build $buildDir --config Release
if ($LASTEXITCODE -ne 0) { throw "standalone core build FAILED with exit code $LASTEXITCODE" }

if ($pyExe) {
    $pyd = Get-ChildItem -Path $buildDir -Filter "edgy_core_py*.pyd" -Recurse | Select-Object -First 1
    if (-not $pyd) { throw "Python was found ($pyExe) but no edgy_core_py*.pyd was produced under $buildDir" }
    Write-Host "standalone core: edgy_core_py module at $($pyd.FullName)"
}

Write-Host "standalone core: OK"
