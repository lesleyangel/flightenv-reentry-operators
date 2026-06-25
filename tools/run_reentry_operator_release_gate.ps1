param(
    [string]$WorkspaceRoot = "",
    [string]$Configuration = "Release",
    [string]$Platform = "x64",
    [string]$Python = "python",
    [int]$RuntimeAcceptanceFutureMaxIterations = 30,
    [string]$RunIdPrefix = "",
    [switch]$SkipBuild,
    [switch]$SkipRuntimeAcceptance
)

$ErrorActionPreference = "Stop"

$OperatorRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($WorkspaceRoot)) {
    $WorkspaceRoot = Split-Path -Parent $OperatorRoot
}

$GateScript = Join-Path $WorkspaceRoot "flightenv-platform-pdk\tools\run_operator_production_release_gate.ps1"
if (-not (Test-Path -LiteralPath $GateScript)) {
    throw "PDK release gate script not found: $GateScript"
}

$GateArgs = @(
    "-NoProfile",
    "-ExecutionPolicy", "Bypass",
    "-File", $GateScript,
    "-WorkspaceRoot", $WorkspaceRoot,
    "-ObjectPackageRoot", (Join-Path $WorkspaceRoot "flightenv-object-reentry-vehicle"),
    "-OperatorPackageRoot", $OperatorRoot,
    "-Configuration", $Configuration,
    "-Platform", $Platform,
    "-Python", $Python,
    "-RuntimeAcceptanceFutureMaxIterations", $RuntimeAcceptanceFutureMaxIterations
)

if (-not [string]::IsNullOrWhiteSpace($RunIdPrefix)) {
    $GateArgs += @("-RunIdPrefix", $RunIdPrefix)
}
if ($SkipBuild) {
    $GateArgs += "-SkipBuild"
}
if ($SkipRuntimeAcceptance) {
    $GateArgs += "-SkipRuntimeAcceptance"
}

& powershell @GateArgs

if ($LASTEXITCODE -ne 0) {
    throw "Reentry operator release gate failed (exit=$LASTEXITCODE)"
}
