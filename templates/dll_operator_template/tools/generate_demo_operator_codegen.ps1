param(
    [string]$Configuration = "Release"
)

$ErrorActionPreference = "Stop"

$TemplateRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$WorkspaceRoot = (Resolve-Path (Join-Path $TemplateRoot "..\..\..")).Path
$PdkRoot = Join-Path $WorkspaceRoot "flightenv-platform-pdk"
$Cli = Join-Path $PdkRoot "tools\flightenv-platform-cli\flightenv-platform-cli.py"
$ObjectFragments = Join-Path $TemplateRoot "object_package_fragments"
$OutDir = Join-Path $TemplateRoot "generated"

if (-not (Test-Path $Cli)) {
    throw "PDK CLI not found: $Cli"
}

python $Cli codegen operator-package `
    --root $PdkRoot `
    --object-package $ObjectFragments `
    --operator-package $TemplateRoot `
    --adapter-id adapter.demo.scalar_bundle `
    --out-dir $OutDir `
    --materialize `
    --cpp-namespace flightenv::demo_operator_template `
    --adapter-header DemoAdapter.hpp `
    --adapter-handle-type DemoAdapterHandle

Write-Host "[OK] generated demo operator glue under $OutDir"
