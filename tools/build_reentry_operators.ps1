param(
    [ValidateSet('Release', 'Debug')]
    [string]$Configuration = 'Release',

    [ValidateSet('x64', 'Win32')]
    [string]$Platform = 'x64',

    [string]$WorkspaceRoot = '',

    [string]$SharedDepsRoot = '',

    [string]$TypedDtoRoot = '',

    [string]$Python = 'python',

    [switch]$VerboseMSBuild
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

function Ensure-Directory {
    param([Parameter(Mandatory = $true)][string]$PathValue)
    if (-not (Test-Path -LiteralPath $PathValue -PathType Container)) {
        New-Item -ItemType Directory -Path $PathValue -Force | Out-Null
    }
}

function Resolve-MSBuild {
    if ($env:MSBUILD_EXE -and (Test-Path -LiteralPath $env:MSBUILD_EXE -PathType Leaf)) {
        return (Resolve-Path -LiteralPath $env:MSBUILD_EXE).Path
    }

    $vswhereCandidates = @(
        "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe",
        "$env:ProgramFiles\Microsoft Visual Studio\Installer\vswhere.exe"
    )
    foreach ($vswhere in $vswhereCandidates) {
        if (-not (Test-Path -LiteralPath $vswhere -PathType Leaf)) {
            continue
        }
        $candidate = & $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -find 'MSBuild\**\Bin\MSBuild.exe' | Select-Object -First 1
        if ($candidate -and (Test-Path -LiteralPath $candidate -PathType Leaf)) {
            return $candidate
        }
    }

    $pathCandidate = Get-Command MSBuild.exe -ErrorAction SilentlyContinue
    if ($pathCandidate -and (Test-Path -LiteralPath $pathCandidate.Source -PathType Leaf)) {
        return $pathCandidate.Source
    }

    throw 'MSBuild not found. Install Visual Studio Build Tools, add MSBuild.exe to PATH, or set MSBUILD_EXE.'
}

function Normalize-ProcessPathEnvironment {
    $envMap = [System.Environment]::GetEnvironmentVariables()
    $pathValue = $envMap['Path']
    if ([string]::IsNullOrEmpty($pathValue)) {
        $pathValue = $envMap['PATH']
    }
    if (-not [string]::IsNullOrEmpty($pathValue)) {
        [System.Environment]::SetEnvironmentVariable('PATH', $null, 'Process')
        [System.Environment]::SetEnvironmentVariable('Path', $pathValue, 'Process')
    }
}

function Copy-GeneratedDependencyIfChanged {
    param(
        [Parameter(Mandatory = $true)][string]$SourcePath,
        [Parameter(Mandatory = $true)][string]$DestinationPath
    )

    if (Test-Path -LiteralPath $DestinationPath -PathType Leaf) {
        $sourceItem = Get-Item -LiteralPath $SourcePath
        $destinationItem = Get-Item -LiteralPath $DestinationPath
        if ($sourceItem.Length -eq $destinationItem.Length) {
            $sourceHash = (Get-FileHash -LiteralPath $SourcePath -Algorithm SHA256).Hash
            $destinationHash = (Get-FileHash -LiteralPath $DestinationPath -Algorithm SHA256).Hash
            if ($sourceHash -eq $destinationHash) {
                return
            }
        }
    }

    Copy-Item -LiteralPath $SourcePath -Destination $DestinationPath -Force
}

function Copy-LegacyRuntimeAliases {
    param(
        [Parameter(Mandatory = $true)][string]$RuntimeSourceRoot,
        [Parameter(Mandatory = $true)][string]$OutputDirectory,
        [Parameter(Mandatory = $true)][string]$LibArch,
        [Parameter(Mandatory = $true)][string]$LibSuffix
    )

    if (-not (Test-Path -LiteralPath $RuntimeSourceRoot -PathType Container)) {
        return
    }

    $runtimeAliases = @(
        @{ Source = 'liblapack.dll'; Target = "lapack_$LibArch`_$LibSuffix.dll" },
        @{ Source = 'libblas.dll'; Target = "blas_$LibArch`_$LibSuffix.dll" }
    )
    foreach ($alias in $runtimeAliases) {
        $sourceDll = Join-Path $RuntimeSourceRoot $alias.Source
        $targetDll = Join-Path $OutputDirectory $alias.Target
        if (Test-Path -LiteralPath $sourceDll -PathType Leaf) {
            Copy-GeneratedDependencyIfChanged -SourcePath $sourceDll -DestinationPath $targetDll
        }
    }
}

function Copy-ThirdPartyRuntimeDlls {
    param(
        [Parameter(Mandatory = $true)][string]$SharedDepsRoot,
        [Parameter(Mandatory = $true)][string]$OutputDirectory
    )

    $thirdPartyRoot = Join-Path $SharedDepsRoot 'bin\third_party_runtime'
    $legacyRuntimeRoot = Join-Path $SharedDepsRoot 'bin\legacy_support_runtime'
    $runtimeDlls = @(
        @{ Root = $thirdPartyRoot; Name = 'mkl_rt.2.dll' },
        @{ Root = $thirdPartyRoot; Name = 'mkl_core.2.dll' },
        @{ Root = $thirdPartyRoot; Name = 'mkl_intel_thread.2.dll' },
        @{ Root = $thirdPartyRoot; Name = 'mkl_def.2.dll' },
        @{ Root = $thirdPartyRoot; Name = 'mkl_avx2.2.dll' },
        @{ Root = $thirdPartyRoot; Name = 'mkl_avx512.2.dll' },
        @{ Root = $thirdPartyRoot; Name = 'mkl_mc3.2.dll' },
        @{ Root = $legacyRuntimeRoot; Name = 'libiomp5md.dll' }
    )
    foreach ($dll in $runtimeDlls) {
        $sourceDll = Join-Path $dll.Root $dll.Name
        if (Test-Path -LiteralPath $sourceDll -PathType Leaf) {
            Copy-GeneratedDependencyIfChanged -SourcePath $sourceDll -DestinationPath (Join-Path $OutputDirectory $dll.Name)
        }
    }
}

$repoRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$workspaceHome = [System.IO.Path]::GetFullPath((Join-Path $repoRoot '..'))

if ([string]::IsNullOrWhiteSpace($SharedDepsRoot)) {
    if (-not [string]::IsNullOrWhiteSpace($env:FLIGHTENV_SHARED_DEPS_ROOT)) {
        $SharedDepsRoot = $env:FLIGHTENV_SHARED_DEPS_ROOT
    }
    else {
        $SharedDepsRoot = Join-Path $workspaceHome '_deps'
    }
}
$SharedDepsRoot = Resolve-PathValue -PathValue $SharedDepsRoot -BasePath $workspaceHome

if ([string]::IsNullOrWhiteSpace($WorkspaceRoot)) {
    if (-not [string]::IsNullOrWhiteSpace($env:FLIGHTENV_DEPS_WORKSPACE_ROOT)) {
        $WorkspaceRoot = $env:FLIGHTENV_DEPS_WORKSPACE_ROOT
    }
    elseif (-not [string]::IsNullOrWhiteSpace($env:FLIGHTENV_WORKSPACE_ROOT)) {
        $WorkspaceRoot = $env:FLIGHTENV_WORKSPACE_ROOT
    }
    else {
        $WorkspaceRoot = Join-Path $SharedDepsRoot 'workspace'
    }
}
$WorkspaceRoot = Resolve-PathValue -PathValue $WorkspaceRoot -BasePath $workspaceHome

if ([string]::IsNullOrWhiteSpace($TypedDtoRoot)) {
    if (-not [string]::IsNullOrWhiteSpace($env:FLIGHTENV_TYPED_DTO_ROOT)) {
        $TypedDtoRoot = $env:FLIGHTENV_TYPED_DTO_ROOT
    }
    else {
        $TypedDtoRoot = Join-Path $workspaceHome '_local_artifacts\platform-pdk\codegen\reentry_vehicle\dev'
    }
}
$TypedDtoRoot = Resolve-PathValue -PathValue $TypedDtoRoot -BasePath $workspaceHome

$pdkRoot = Join-Path $workspaceHome 'flightenv-platform-pdk'
$pdkCli = Join-Path $pdkRoot 'tools\flightenv-platform-cli\flightenv-platform-cli.py'
$objectPackageRoot = Join-Path $workspaceHome 'flightenv-object-reentry-vehicle'
if (-not (Test-Path -LiteralPath $pdkCli -PathType Leaf)) {
    throw "PDK CLI not found for TypedDTO generation: $pdkCli"
}
if (-not (Test-Path -LiteralPath $objectPackageRoot -PathType Container)) {
    throw "Object package not found for TypedDTO generation: $objectPackageRoot"
}
& $Python $pdkCli codegen typed-dto `
    --root $pdkRoot `
    --object-package $objectPackageRoot `
    --out-dir $TypedDtoRoot
if ($LASTEXITCODE -ne 0) {
    throw "TypedDTO codegen failed with exit code $LASTEXITCODE"
}

$fieldDispatchGenerator = Join-Path $repoRoot 'tools\generate_field_operator_dispatch.ps1'
if (-not (Test-Path -LiteralPath $fieldDispatchGenerator -PathType Leaf)) {
    throw "Field operator dispatch generator not found: $fieldDispatchGenerator"
}
& powershell -NoProfile -ExecutionPolicy Bypass -File $fieldDispatchGenerator `
    -WorkspaceRoot $workspaceHome `
    -Python $Python
if ($LASTEXITCODE -ne 0) {
    throw "Field operator dispatch codegen failed with exit code $LASTEXITCODE"
}

$fieldVsProjectSync = Join-Path $repoRoot 'tools\sync_operator_vs_project.ps1'
if (-not (Test-Path -LiteralPath $fieldVsProjectSync -PathType Leaf)) {
    throw "Field operator VS project sync script not found: $fieldVsProjectSync"
}
& powershell -NoProfile -ExecutionPolicy Bypass -File $fieldVsProjectSync
if ($LASTEXITCODE -ne 0) {
    throw "Field operator VS project sync failed with exit code $LASTEXITCODE"
}

$legacyLibArch = if ($Platform -eq 'x64') { 'win64' } else { 'win32' }
$legacyLibSuffix = if ($Configuration -eq 'Debug') { 'MTd' } else { 'MT' }

$requiredDeps = @(
    (Join-Path $SharedDepsRoot 'include\nlohmann\json.hpp'),
    (Join-Path $TypedDtoRoot 'include\flightenv_typed_dto\fe_typed_dto_c.h'),
    (Join-Path $SharedDepsRoot ("lib\legacy_blas_lapack\blas_{0}_{1}.lib" -f $legacyLibArch, $legacyLibSuffix)),
    (Join-Path $SharedDepsRoot ("lib\legacy_blas_lapack\lapack_{0}_{1}.lib" -f $legacyLibArch, $legacyLibSuffix))
)
foreach ($path in $requiredDeps) {
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
        throw "Missing reentry operator dependency: $path"
    }
}

Ensure-Directory -PathValue $WorkspaceRoot
$projects = @(
    @{
        Name = 'ReentryBallisticAdapters'
        Path = Join-Path $repoRoot 'ReentryBallisticAdapters\ReentryBallisticAdapters.vcxproj'
        Output = Join-Path $WorkspaceRoot ("{0}\{1}\ReentryBallisticAdapters.exe" -f $Platform, $Configuration)
    },
    @{
        Name = 'ReentryBallisticOperators'
        Path = Join-Path $repoRoot 'ReentryBallisticAdapters\ReentryBallisticOperators.vcxproj'
        Output = Join-Path $WorkspaceRoot ("{0}\{1}\ReentryBallisticOperators.dll" -f $Platform, $Configuration)
    },
    @{
        Name = 'ReentryFieldOperators'
        Path = Join-Path $repoRoot 'ReentryFieldOperators\ReentryFieldOperators.vcxproj'
        Output = Join-Path $WorkspaceRoot ("{0}\{1}\ReentryFieldOperators.dll" -f $Platform, $Configuration)
    }
)
foreach ($project in $projects) {
    if (-not (Test-Path -LiteralPath $project.Path -PathType Leaf)) {
        throw "Reentry operator VS project not found: $($project.Path)"
    }
}

$msbuild = Resolve-MSBuild
$verbosity = if ($VerboseMSBuild) { 'normal' } else { 'minimal' }

Write-Host 'FlightEnvReentryOperators build'
Write-Host "  repo        = $repoRoot"
Write-Host "  config      = $Configuration"
Write-Host "  platform    = $Platform"
Write-Host "  workspace   = $WorkspaceRoot"
Write-Host "  shared deps = $SharedDepsRoot"
Write-Host "  typed dto   = $TypedDtoRoot"
Write-Host "  MSBuild     = $msbuild"

Normalize-ProcessPathEnvironment

foreach ($project in $projects) {
    & $msbuild $project.Path `
        /m `
        "/p:Configuration=$Configuration" `
        "/p:Platform=$Platform" `
        "/p:FlightEnvDepsWorkspaceRoot=$WorkspaceRoot" `
        "/p:FlightEnvSharedDepsRoot=$SharedDepsRoot" `
        "/p:FlightEnvTypedDtoRoot=$TypedDtoRoot" `
        "/v:$verbosity"

    if ($LASTEXITCODE -ne 0) {
        throw "Build failed: $($project.Name)"
    }
}

$outputDirectory = Join-Path $WorkspaceRoot ("{0}\{1}" -f $Platform, $Configuration)
Copy-LegacyRuntimeAliases `
    -RuntimeSourceRoot (Join-Path $SharedDepsRoot 'bin\legacy_support_runtime') `
    -OutputDirectory $outputDirectory `
    -LibArch $legacyLibArch `
    -LibSuffix $legacyLibSuffix
Copy-ThirdPartyRuntimeDlls `
    -SharedDepsRoot $SharedDepsRoot `
    -OutputDirectory $outputDirectory

foreach ($project in $projects) {
    if (-not (Test-Path -LiteralPath $project.Output -PathType Leaf)) {
        throw "Expected reentry operator output was not produced: $($project.Output)"
    }
    Write-Host "Built reentry operator: $($project.Output)"
}
