# The ONE list of supported Cinema 4D generations (audit 2026-08-06, issue
# 31: it was hardcoded independently in four scripts). Dot-source this file:
#   . (Join-Path $PSScriptRoot "generations.ps1")
# Adding a generation: extend $EdgyGenerationSdks here, nothing else.

# generation -> SDK zip name (consumed by setup_deps.ps1; the KEYS are the
# generation list every other script iterates)
$EdgyGenerationSdks = [ordered]@{
    # 2024.0.2, the OLDEST SDK Maxon still offers for the 2024 cycle, on
    # purpose: C4D loads plugins upwards only inside a generation, so a
    # 2024.5.1 build is rejected without a word by every 2024.0-2024.4
    # install (customer report 2026-08-31, C4D 2024.2.0 on macOS). Building
    # against the floor covers the whole 2024 line. Safe because nothing here
    # touches NimbusBaseInterface, the one API behind the 2024.2/2024.3 ABI
    # break (Maxon hotfixed it in 2024.3.2 anyway).
    "2024" = "Cinema_4D_CPP_SDK_2024_0_2.zip"
    "2025" = "Cinema_4D_CPP_SDK_2025_0_1.zip"
    "2026" = "Cinema_4D_CPP_SDK_2026_0_0.zip"
}
$EdgyGenerations = @($EdgyGenerationSdks.Keys)

function Resolve-Gens([string]$Gen) {
    if ($Gen -eq "all") { return $EdgyGenerations }
    return @($Gen)
}
