param(
    [string]$WorkspaceRoot = '',
    [string]$Python = 'python',
    [string]$Out = '',
    [switch]$AuditOnly
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Resolve-PathValue {
    param(
        [Parameter(Mandatory = $true)][string]$PathValue,
        [Parameter(Mandatory = $true)][string]$BasePath
    )

    if ([System.IO.Path]::IsPathRooted($PathValue)) {
        return [System.IO.Path]::GetFullPath($PathValue)
    }
    return [System.IO.Path]::GetFullPath((Join-Path -Path $BasePath -ChildPath $PathValue))
}

$repoRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
if ([string]::IsNullOrWhiteSpace($WorkspaceRoot)) {
    $WorkspaceRoot = [System.IO.Path]::GetFullPath((Join-Path $repoRoot '..'))
}
else {
    $WorkspaceRoot = Resolve-PathValue -PathValue $WorkspaceRoot -BasePath (Join-Path $repoRoot '..')
}

$pdkCli = Join-Path $WorkspaceRoot 'flightenv-platform-pdk\tools\flightenv-platform-cli\flightenv-platform-cli.py'
$objectPackageRoot = Join-Path $WorkspaceRoot 'flightenv-object-reentry-vehicle'
$dispatchManifest = Join-Path $repoRoot 'tools\reentry_field_dispatch_manifest.json'

if (-not (Test-Path -LiteralPath $pdkCli -PathType Leaf)) {
    throw "PDK CLI not found: $pdkCli"
}
if (-not (Test-Path -LiteralPath $objectPackageRoot -PathType Container)) {
    throw "Object package not found: $objectPackageRoot"
}
if (-not (Test-Path -LiteralPath $dispatchManifest -PathType Leaf)) {
    throw "Dispatch manifest not found: $dispatchManifest"
}

if ([string]::IsNullOrWhiteSpace($Out)) {
    $Out = Join-Path $repoRoot '_generated\reentry_field_dispatch_audit.json'
}
$Out = Resolve-PathValue -PathValue $Out -BasePath $repoRoot

$command = if ($AuditOnly) { 'audit' } else { 'codegen' }
& $Python $pdkCli $command operator-package `
    --root (Join-Path $WorkspaceRoot 'flightenv-platform-pdk') `
    --object-package $objectPackageRoot `
    --operator-package $repoRoot `
    --operator-dispatch-manifest $dispatchManifest `
    --out $Out

if ($LASTEXITCODE -ne 0) {
    throw "Field operator dispatch $command failed with exit code $LASTEXITCODE"
}

Write-Host "Field operator dispatch $command completed: $Out"
