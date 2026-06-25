param(
    [switch]$Check
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$repoRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$projectDir = Join-Path $repoRoot 'ReentryFieldOperators'
$projectPath = Join-Path $projectDir 'ReentryFieldOperators.vcxproj'
$filtersPath = Join-Path $projectDir 'ReentryFieldOperators.vcxproj.filters'

function Get-RelativeProjectPath {
    param([Parameter(Mandatory = $true)][string]$PathValue)

    $basePath = [System.IO.Path]::GetFullPath($projectDir).TrimEnd('\') + '\'
    $baseUri = [Uri]$basePath
    $targetUri = [Uri][System.IO.Path]::GetFullPath($PathValue)
    $relative = [Uri]::UnescapeDataString($baseUri.MakeRelativeUri($targetUri).ToString())
    return $relative.Replace('/', '\')
}

function Select-ExistingFiles {
    param([Parameter(Mandatory = $true)][string[]]$PathValues)

    $PathValues |
        Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } |
        ForEach-Object { [System.IO.Path]::GetFullPath($_) } |
        Sort-Object -Unique
}

function Get-ProjectFileInventory {
    $compileFiles = @()
    $compileFiles += Join-Path $projectDir 'ReentryFieldOperators.cpp'
    $compileFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\algorithms') -Filter 'ReentryField*.cpp' -File | ForEach-Object FullName
    $compileFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\adapter') -Filter 'ReentryField*.cpp' -File | ForEach-Object FullName
    $compileFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\operators') -Filter '*.cpp' -File |
        Where-Object { $_.Name -ne 'ReentryFieldOperatorDispatch.cpp' } |
        ForEach-Object FullName
    $compileFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\operators\generated') -Filter '*.cpp' -File | ForEach-Object FullName

    $includeFiles = @()
    $includeFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\algorithms') -Filter 'ReentryField*.hpp' -File | ForEach-Object FullName
    $includeFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\adapter') -Filter 'ReentryField*.hpp' -File | ForEach-Object FullName
    $includeFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\operators') -Filter '*.hpp' -File | ForEach-Object FullName
    $includeFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\operators\generated') -Filter '*.hpp' -File | ForEach-Object FullName
    $includeFiles += Get-ChildItem -LiteralPath (Join-Path $repoRoot 'src\operators\reentry_field') -Filter '*.hpp' -File | ForEach-Object FullName

    return [pscustomobject]@{
        Compile = @(Select-ExistingFiles -PathValues $compileFiles | ForEach-Object { Get-RelativeProjectPath -PathValue $_ })
        Include = @(Select-ExistingFiles -PathValues $includeFiles | ForEach-Object { Get-RelativeProjectPath -PathValue $_ })
    }
}

function Get-SourceFilter {
    param([Parameter(Mandatory = $true)][string]$RelativePath)

    if ($RelativePath -eq 'ReentryFieldOperators.cpp') {
        return 'Source Files'
    }
    if ($RelativePath -like '..\src\algorithms\*') {
        return 'Source Files\Algorithms'
    }
    if ($RelativePath -like '..\src\adapter\*') {
        return 'Source Files\Adapter Bridge'
    }
    if ($RelativePath -like '..\src\operators\generated\*') {
        return 'Source Files\Generated'
    }
    if ($RelativePath -like '..\src\operators\*') {
        return 'Source Files\Operators'
    }
    return 'Source Files'
}

function Get-HeaderFilter {
    param([Parameter(Mandatory = $true)][string]$RelativePath)

    if ($RelativePath -like '..\src\algorithms\*') {
        return 'Header Files\Algorithms'
    }
    if ($RelativePath -like '..\src\adapter\*') {
        return 'Header Files\Adapter Bridge'
    }
    if ($RelativePath -like '..\src\operators\generated\*') {
        return 'Header Files\Generated'
    }
    if ($RelativePath -like '..\src\operators\reentry_field\*') {
        return 'Header Files\Operators\Reentry Field'
    }
    if ($RelativePath -like '..\src\operators\*') {
        return 'Header Files\Operators'
    }
    return 'Header Files'
}

function New-ProjectItemsXml {
    param([Parameter(Mandatory = $true)]$Inventory)

    $lines = @()
    $lines += '  <ItemGroup>'
    foreach ($item in $Inventory.Compile) {
        $lines += "    <ClCompile Include=`"$item`" />"
    }
    $lines += '  </ItemGroup>'
    $lines += '  <ItemGroup>'
    foreach ($item in $Inventory.Include) {
        $lines += "    <ClInclude Include=`"$item`" />"
    }
    $lines += '  </ItemGroup>'
    return ($lines -join "`r`n") + "`r`n"
}

function New-FiltersXml {
    param([Parameter(Mandatory = $true)]$Inventory)

    $filters = @(
        @{ Name = 'Source Files'; Guid = '{4877C215-E7EF-44C9-9375-77D9C9D9FC07}'; Extensions = 'cpp;c;cc;cxx' },
        @{ Name = 'Source Files\Algorithms'; Guid = '{39D57D0B-5F91-47A8-9E09-05FBB56F85C8}' },
        @{ Name = 'Source Files\Adapter Bridge'; Guid = '{01A4B105-2503-4A5C-9395-44914871521B}' },
        @{ Name = 'Source Files\Operators'; Guid = '{3B4D0F68-58AE-402B-9801-CB72D8DFE9D6}' },
        @{ Name = 'Source Files\Generated'; Guid = '{470F68DB-A27C-42E9-8E4A-7AD52C72E6CC}' },
        @{ Name = 'Header Files'; Guid = '{293D4268-6F2F-46B4-B987-B79AA63775B7}'; Extensions = 'h;hpp;hxx' },
        @{ Name = 'Header Files\Algorithms'; Guid = '{35BB52C3-D778-4ED3-A1A5-246B454B2E9D}' },
        @{ Name = 'Header Files\Adapter Bridge'; Guid = '{962CC023-7207-4F74-B8E5-FA4894F6B35C}' },
        @{ Name = 'Header Files\Operators'; Guid = '{01C2819D-B9C5-4CC9-9435-A79B43D39B60}' },
        @{ Name = 'Header Files\Generated'; Guid = '{D4065398-768F-4471-A012-5AFB13E6884D}' },
        @{ Name = 'Header Files\Operators\Reentry Field'; Guid = '{79443025-7E5D-49C4-AC30-3112266EAE68}' }
    )

    $lines = @(
        '<?xml version="1.0" encoding="utf-8"?>',
        '<Project ToolsVersion="4.0" xmlns="http://schemas.microsoft.com/developer/msbuild/2003">',
        '  <ItemGroup>'
    )
    foreach ($filter in $filters) {
        $lines += "    <Filter Include=`"$($filter.Name)`">"
        $lines += "      <UniqueIdentifier>$($filter.Guid)</UniqueIdentifier>"
        if ($filter.ContainsKey('Extensions')) {
            $lines += "      <Extensions>$($filter.Extensions)</Extensions>"
        }
        $lines += '    </Filter>'
    }
    $lines += '  </ItemGroup>'
    $lines += '  <ItemGroup>'
    foreach ($item in $Inventory.Compile) {
        $lines += "    <ClCompile Include=`"$item`">"
        $lines += "      <Filter>$(Get-SourceFilter -RelativePath $item)</Filter>"
        $lines += '    </ClCompile>'
    }
    $lines += '  </ItemGroup>'
    $lines += '  <ItemGroup>'
    foreach ($item in $Inventory.Include) {
        $lines += "    <ClInclude Include=`"$item`">"
        $lines += "      <Filter>$(Get-HeaderFilter -RelativePath $item)</Filter>"
        $lines += '    </ClInclude>'
    }
    $lines += '  </ItemGroup>'
    $lines += '</Project>'
    return ($lines -join "`r`n") + "`r`n"
}

function New-ProjectXml {
    param([Parameter(Mandatory = $true)]$Inventory)

    $current = Get-Content -LiteralPath $projectPath -Raw -Encoding UTF8
    $target = '<Import Project="$(VCTargetsPath)\Microsoft.Cpp.targets" />'
    $targetIndex = $current.IndexOf($target)
    if ($targetIndex -lt 0) {
        throw "Could not find MSBuild targets import in $projectPath"
    }
    $beforeTargets = $current.Substring(0, $targetIndex)
    $sourceGroup = [regex]::Match($beforeTargets, '(?s)<ItemGroup>\s*<ClCompile Include=')
    if (-not $sourceGroup.Success) {
        throw "Could not find C++ source item group insertion point in $projectPath"
    }
    $prefix = $current.Substring(0, $sourceGroup.Index).TrimEnd()
    $suffix = $current.Substring($targetIndex).TrimStart()
    return $prefix + "`r`n" + (New-ProjectItemsXml -Inventory $Inventory) + '  ' + $suffix
}

function Write-IfChanged {
    param(
        [Parameter(Mandatory = $true)][string]$PathValue,
        [Parameter(Mandatory = $true)][string]$Content
    )

    $existing = if (Test-Path -LiteralPath $PathValue -PathType Leaf) {
        Get-Content -LiteralPath $PathValue -Raw -Encoding UTF8
    } else {
        ''
    }
    if ($existing -eq $Content) {
        return $false
    }
    $utf8NoBom = New-Object System.Text.UTF8Encoding $false
    [System.IO.File]::WriteAllText($PathValue, $Content, $utf8NoBom)
    return $true
}

$inventory = Get-ProjectFileInventory
$projectXml = New-ProjectXml -Inventory $inventory
$filtersXml = New-FiltersXml -Inventory $inventory

if ($Check) {
    $currentProject = Get-Content -LiteralPath $projectPath -Raw -Encoding UTF8
    $currentFilters = Get-Content -LiteralPath $filtersPath -Raw -Encoding UTF8
    if ($currentProject -ne $projectXml -or $currentFilters -ne $filtersXml) {
        throw 'ReentryFieldOperators VS project files are not synchronized. Run tools\sync_operator_vs_project.ps1.'
    }
    Write-Host 'ReentryFieldOperators VS project files are synchronized.'
    return
}

$projectChanged = Write-IfChanged -PathValue $projectPath -Content $projectXml
$filtersChanged = Write-IfChanged -PathValue $filtersPath -Content $filtersXml

Write-Host "ReentryFieldOperators VS sync complete."
Write-Host "  ClCompile = $($inventory.Compile.Count)"
Write-Host "  ClInclude = $($inventory.Include.Count)"
Write-Host "  project changed = $projectChanged"
Write-Host "  filters changed = $filtersChanged"
