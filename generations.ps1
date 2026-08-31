# The ONE list of supported Cinema 4D generations (audit 2026-08-06, issue
# 31: it was hardcoded independently in four scripts). Dot-source this file:
#   . (Join-Path $PSScriptRoot "generations.ps1")
# Adding a generation: extend $EdgyGenerationSdks here, nothing else.

# generation -> SDK zip name (consumed by setup_deps.ps1; the KEYS are the
# generation list every other script iterates)
$EdgyGenerationSdks = [ordered]@{
    "2024" = "Cinema_4D_CPP_SDK_2024_5_1.zip"
    "2025" = "Cinema_4D_CPP_SDK_2025_0_1.zip"
    "2026" = "Cinema_4D_CPP_SDK_2026_0_0.zip"
}
$EdgyGenerations = @($EdgyGenerationSdks.Keys)

function Resolve-Gens([string]$Gen) {
    if ($Gen -eq "all") { return $EdgyGenerations }
    return @($Gen)
}
