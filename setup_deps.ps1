# setup_deps.ps1 - idempotent dependency setup for the Edgy C++ port.
#
# Unpacks the C4D SDKs (2024/2025/2026) and ProjectTool from Q:\CODE\c4d_sdk,
# clones + builds Manifold (static, Release x64, /MD to match C4D plugins).
# Re-running skips whatever is already present - each step checks for its
# own output before doing any work.

# -DepsOnly: build ONLY the manifold dependency trees the standalone core
# needs (the /MT tree; the /MD tree is C4D-only). This is the CI entry point
# (core-ci arc): a rented runner has no C4D SDK zips and must never need them.
param(
    [switch]$DepsOnly
)

$ErrorActionPreference = "Stop"
$cppRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
# EDGY_C4D_SDK_DIR overrides the machine-local SDK zip folder (audit 2026-08-15)
$sdkSrc = if ($env:EDGY_C4D_SDK_DIR) { $env:EDGY_C4D_SDK_DIR } else { "Q:\CODE\c4d_sdk" }

if (-not $DepsOnly) {
# --- Step 1: C4D SDKs ---------------------------------------------------
. (Join-Path $cppRoot "generations.ps1")
$sdks = $EdgyGenerationSdks
foreach ($gen in $sdks.Keys) {
    $dest = Join-Path $cppRoot "sdk\$gen"
    if ((Test-Path (Join-Path $dest "frameworks")) -and (Test-Path (Join-Path $dest "plugins"))) {
        Write-Host "[skip] SDK $gen already unpacked at $dest"
        continue
    }
    $zip = Join-Path $sdkSrc $sdks[$gen]
    if (-not (Test-Path $zip)) { throw "SDK zip not found: $zip" }
    Write-Host "[unzip] $zip -> $dest"
    New-Item -ItemType Directory -Force $dest | Out-Null
    Expand-Archive -Path $zip -DestinationPath $dest -Force

    # normalize: some zips wrap everything in one subfolder - flatten it
    if (-not (Test-Path (Join-Path $dest "frameworks"))) {
        $entries = Get-ChildItem $dest
        if ($entries.Count -eq 1 -and $entries[0].PSIsContainer) {
            Write-Host "  normalizing: flattening wrapper folder '$($entries[0].Name)'"
            Get-ChildItem $entries[0].FullName | Move-Item -Destination $dest
            Remove-Item $entries[0].FullName -Recurse -Force
        }
    }
    if (-not ((Test-Path (Join-Path $dest "frameworks")) -and (Test-Path (Join-Path $dest "plugins")))) {
        throw "SDK $gen unpacked but 'frameworks'/'plugins' not found under $dest"
    }
    Write-Host "  ok: $dest\frameworks, $dest\plugins"
}
}

if (-not $DepsOnly) {
# --- Step 1: ProjectTool -------------------------------------------------
$ptDest = Join-Path $cppRoot "tooling\projecttool"
$ptExe = Get-ChildItem $ptDest -Recurse -Filter "kernel_app_64bit.exe" -ErrorAction SilentlyContinue | Select-Object -First 1
if ($ptExe) {
    Write-Host "[skip] ProjectTool already unpacked, exe at $($ptExe.FullName)"
} else {
    $zip = Join-Path $sdkSrc "ProjectTool_S24.zip"
    if (-not (Test-Path $zip)) { throw "ProjectTool zip not found: $zip" }
    Write-Host "[unzip] $zip -> $ptDest"
    New-Item -ItemType Directory -Force $ptDest | Out-Null
    Expand-Archive -Path $zip -DestinationPath $ptDest -Force
    $ptExe = Get-ChildItem $ptDest -Recurse -Filter "kernel_app_64bit.exe" -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $ptExe) { throw "ProjectTool unpacked but kernel_app_64bit.exe not found under $ptDest" }
    Write-Host "  ok: $($ptExe.FullName)"
}
}

# --- Step 1: Manifold clone -----------------------------------------------
$manifoldDir = Join-Path $cppRoot "manifold"
$pinnedTagFile = Join-Path $manifoldDir "PINNED_TAG.txt"
if (Test-Path (Join-Path $manifoldDir ".git")) {
    $pinnedTag = if (Test-Path $pinnedTagFile) { (Get-Content $pinnedTagFile -Raw).Trim() } else { "unknown" }
    Write-Host "[skip] manifold already cloned at $manifoldDir (tag $pinnedTag)"
} else {
    $wantTag = "v3.5.2"
    Write-Host "[clone] manifold $wantTag -> $manifoldDir"
    git clone --depth 1 --branch $wantTag https://github.com/elalish/manifold $manifoldDir
    if ($LASTEXITCODE -ne 0) {
        Write-Host "  tag $wantTag not found, picking the highest v3.* tag from the remote"
        $tags = git ls-remote --tags https://github.com/elalish/manifold |
            ForEach-Object { ($_ -split "refs/tags/")[1] } |
            Where-Object { $_ -match '^v3\.\d+\.\d+$' }
        $wantTag = $tags | Sort-Object { [version]($_ -replace '^v', '') } | Select-Object -Last 1
        if (-not $wantTag) { throw "no v3.* tag found on the manifold remote" }
        Write-Host "  using $wantTag"
        git clone --depth 1 --branch $wantTag https://github.com/elalish/manifold $manifoldDir
        if ($LASTEXITCODE -ne 0) { throw "manifold clone failed for tag $wantTag" }
    }
    Set-Content -Path $pinnedTagFile -Value $wantTag -NoNewline
    $pinnedTag = $wantTag
    Write-Host "  ok: $manifoldDir (tag $wantTag, recorded in $pinnedTagFile)"
}

# Configures and builds one manifold tree. $ExtraArgs is what tells the two
# trees below apart - everything else about them is identical.
function Invoke-ManifoldBuild {
    param([string]$Src, [string]$Build, [string[]]$ExtraArgs = @())
    $cmakeArgs = @(
        "-S", $Src, "-B", $Build, "-A", "x64",
        "-DMANIFOLD_TEST=OFF", "-DMANIFOLD_PYBIND=OFF", "-DMANIFOLD_PAR=ON",
        "-DMANIFOLD_USE_BUILTIN_TBB=ON",
        "-DMANIFOLD_CROSS_SECTION=ON", "-DBUILD_SHARED_LIBS=OFF"
    ) + $ExtraArgs
    $generator = "Visual Studio 17 2022"
    Write-Host "[cmake] configuring manifold ($generator) -> $Build"
    cmake @cmakeArgs -G $generator
    if ($LASTEXITCODE -ne 0) {
        Write-Host "  generator '$generator' failed, asking vswhere for the installed VS instead"
        $vswhere = "C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe"
        if (-not (Test-Path $vswhere)) { throw "vswhere.exe not found - install Visual Studio C++ tools" }
        $vsMajor = (& $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationVersion) -split '\.' | Select-Object -First 1
        $generator = switch ($vsMajor) {
            "18" { "Visual Studio 18 2026" }
            "17" { "Visual Studio 17 2022" }
            default { throw "no known cmake generator for installed VS major version $vsMajor" }
        }
        Write-Host "  retrying with '$generator'"
        cmake @cmakeArgs -G $generator
        if ($LASTEXITCODE -ne 0) { throw "cmake configure failed with generator '$generator'" }
    }

    Write-Host "[build] manifold Release x64 -> $Build"
    cmake --build $Build --config Release --parallel
    if ($LASTEXITCODE -ne 0) { throw "manifold build failed for $Build" }
}

if (-not $DepsOnly) {
# --- Step 1: Manifold build (static, Release x64, /MD) --------------------
# This is the tree the SHIPPING C4D plugin links (cpp/projectdefinition.txt).
# Leave it dynamic-CRT: a C4D plugin lives inside C4D's own /MD process.
$buildDir = Join-Path $manifoldDir "build"
$manifoldLib = Join-Path $buildDir "lib\Release\manifold.lib"
if (Test-Path $manifoldLib) {
    Write-Host "[skip] manifold already built: $manifoldLib"
} else {
    Invoke-ManifoldBuild -Src $manifoldDir -Build $buildDir
    if (-not (Test-Path $manifoldLib)) { throw "build finished but $manifoldLib not found" }
    Write-Host "  ok: $manifoldLib"
}
}

# --- Step 1: Manifold build, second tree (static, Release x64, /MT) -------
# The STANDALONE core stack (cpp/core_standalone) links this one instead.
# Reason: the Python module it produces is loaded into a HOST process we do
# not control. Blender ships its own msvcp140.dll app-local and loads it
# before any addon runs - 14.29 on Blender 4.5 - and the Windows loader
# resolves a dynamic-CRT .pyd's msvcp140 import to that already-loaded copy,
# which crashed the module outright. A statically linked CRT makes the
# module self-contained on every host. The /MD tree above is untouched.
$buildDirMt = Join-Path $manifoldDir "build_mt"
$manifoldLibMt = Join-Path $buildDirMt "lib\Release\manifold.lib"
if (Test-Path $manifoldLibMt) {
    Write-Host "[skip] manifold (static CRT) already built: $manifoldLibMt"
} else {
    Invoke-ManifoldBuild -Src $manifoldDir -Build $buildDirMt -ExtraArgs @("-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded")
}
if (-not (Test-Path $manifoldLibMt)) { throw "static-CRT build finished but $manifoldLibMt not found" }
$clipperLibMt = Join-Path $buildDirMt "_deps\clipper2-build\Release\Clipper2.lib"
if (-not (Test-Path $clipperLibMt)) { throw "static-CRT build finished but $clipperLibMt not found" }
# The 'mt' token in oneTBB's own output directory name is its signal that it
# honored CMAKE_MSVC_RUNTIME_LIBRARY. An '_md_release' directory here means
# the flag was ignored and the module would still import msvcp140.
$tbbLibMt = Get-ChildItem (Join-Path $buildDirMt "msvc_*_mt_release\tbb12.lib") -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $tbbLibMt) { throw "static-CRT build finished but no msvc_*_mt_release\tbb12.lib found under $buildDirMt - oneTBB ignored CMAKE_MSVC_RUNTIME_LIBRARY" }
Write-Host "  ok: $manifoldLibMt"
Write-Host "  ok: $clipperLibMt"
Write-Host "  ok: $($tbbLibMt.FullName)"

if (-not $DepsOnly) {
Write-Host "[libs] Release static libraries under $buildDir :"
Get-ChildItem $buildDir -Recurse -Filter "*.lib" -ErrorAction SilentlyContinue |
    Where-Object { $_.FullName -match '\\Release\\' } |
    ForEach-Object { Write-Host "  $($_.FullName)" }
}

if ($DepsOnly) {
    Write-Host "[done] -DepsOnly: manifold /MT tree only (no SDKs, no ProjectTool, no /MD tree) | manifold tag: $pinnedTag"
} else {
    Write-Host "[done] SDKs: $($sdks.Keys -join ', ') | ProjectTool: $($ptExe.FullName) | manifold tag: $pinnedTag"
}
