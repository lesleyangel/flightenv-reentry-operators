param(
    [switch]$RequireNoTypedRequestJson
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
try {
    [Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
    [Console]::InputEncoding = [System.Text.UTF8Encoding]::new($false)
    $OutputEncoding = [Console]::OutputEncoding
} catch {
    $OutputEncoding = [System.Text.UTF8Encoding]::new($false)
}

function Add-Finding {
    param(
        [Parameter(Mandatory = $true)][AllowEmptyCollection()][System.Collections.ArrayList]$Findings,
        [Parameter(Mandatory = $true)][string]$Severity,
        [Parameter(Mandatory = $true)][string]$Message,
        [string]$Path = ''
    )
    $item = [ordered]@{
        severity = $Severity
        message = $Message
    }
    if (-not [string]::IsNullOrWhiteSpace($Path)) {
        $item.path = $Path
    }
    [void]$Findings.Add($item)
}

function Read-Text {
    param([Parameter(Mandatory = $true)][string]$PathValue)
    if (-not (Test-Path -LiteralPath $PathValue -PathType Leaf)) {
        throw "file not found: $PathValue"
    }
    return [System.IO.File]::ReadAllText($PathValue, [System.Text.UTF8Encoding]::new($false))
}

$repoRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$workspaceRoot = [System.IO.Path]::GetFullPath((Join-Path $repoRoot '..'))
$findings = [System.Collections.ArrayList]::new()

$algorithmFiles = @(
    Join-Path $repoRoot 'src\algorithms\ReentryBallisticTransitionAlgorithm.hpp'
    Join-Path $repoRoot 'src\algorithms\ReentryBallisticTransitionAlgorithm.cpp'
    Join-Path $repoRoot 'src\algorithms\ReentryFieldOperatorAlgorithms.hpp'
    Join-Path $repoRoot 'src\algorithms\ReentryFieldOperatorAlgorithms.cpp'
)

foreach ($file in $algorithmFiles) {
    $text = Read-Text -PathValue $file
    foreach ($pattern in @('nlohmann', 'json::', 'request_json', 'inline_payload_json', 'ParseRequest')) {
        if ($text.Contains($pattern)) {
            Add-Finding -Findings $findings -Severity 'error' -Message "typed algorithm core contains JSON/wrapper token: $pattern" -Path $file
        }
    }
}

$typedBridgeFiles = @(
    Join-Path $repoRoot 'src\adapter\ReentryFieldTypedInputBridge.hpp'
    Join-Path $repoRoot 'src\adapter\ReentryFieldTypedInputBridge.cpp'
)
foreach ($file in $typedBridgeFiles) {
    $text = Read-Text -PathValue $file
    foreach ($pattern in @('nlohmann', 'json::', 'request_json', 'inline_payload_json', 'ParseRequest')) {
        if ($text.Contains($pattern)) {
            Add-Finding -Findings $findings -Severity 'error' -Message "typed input bridge contains JSON/wrapper token: $pattern" -Path $file
        }
    }
}

$adapterFiles = @(
    Join-Path $repoRoot 'ReentryBallisticAdapters\ReentryBallisticAdapters.cpp'
    Join-Path $repoRoot 'ReentryFieldOperators\ReentryFieldOperators.cpp'
)

$typedRequestJsonCount = 0
foreach ($file in $adapterFiles) {
    $text = Read-Text -PathValue $file
    if (-not $text.Contains('flightenv_adapter_execute_typed_v2')) {
        Add-Finding -Findings $findings -Severity 'error' -Message 'adapter does not export flightenv_adapter_execute_typed_v2' -Path $file
    }
    if (-not ($text.Contains('AdapterTypedExecuteRequestV2') -or $text.Contains('typed_request'))) {
        Add-Finding -Findings $findings -Severity 'error' -Message 'adapter does not consume typed execute request types' -Path $file
    }
    $matches = [regex]::Matches($text, 'ParseRequest\s*\(\s*typed_request->request_json\s*\)')
    $typedRequestJsonCount += $matches.Count
    if ($matches.Count -gt 0) {
        $severity = if ($RequireNoTypedRequestJson) { 'error' } else { 'warning' }
        Add-Finding -Findings $findings -Severity $severity -Message "typed ABI v2 still parses request_json for wrapper/context metadata ($($matches.Count) occurrence(s))" -Path $file
    }
}

$errorCount = @($findings | Where-Object { $_.severity -eq 'error' }).Count
$warningCount = @($findings | Where-Object { $_.severity -eq 'warning' }).Count
$report = [ordered]@{
    schema_version = 'flightenv.reentry_operators.typed_adapter_boundary_audit.v1'
    generated_at_utc = [DateTime]::UtcNow.ToString('yyyy-MM-ddTHH:mm:ssZ')
    repo_root = $repoRoot
    require_no_typed_request_json = [bool]$RequireNoTypedRequestJson
    summary = [ordered]@{
        algorithm_file_count = $algorithmFiles.Count
        typed_bridge_file_count = $typedBridgeFiles.Count
        adapter_file_count = $adapterFiles.Count
        typed_request_json_parse_count = $typedRequestJsonCount
        finding_count = $findings.Count
        warning_count = $warningCount
        error_count = $errorCount
    }
    findings = @($findings)
}

$outPath = Join-Path $workspaceRoot '_local_artifacts\reentry-operators\audits\typed_adapter_boundary_audit.json'
$outDir = Split-Path -Parent $outPath
if (-not (Test-Path -LiteralPath $outDir -PathType Container)) {
    New-Item -ItemType Directory -Path $outDir -Force | Out-Null
}
$json = $report | ConvertTo-Json -Depth 20
[System.IO.File]::WriteAllText($outPath, $json, [System.Text.UTF8Encoding]::new($false))

Write-Host "[OK] typed adapter boundary audit written: $outPath"
Write-Host "[OK] errors=$errorCount warnings=$warningCount typed_request_json_parse_count=$typedRequestJsonCount"
if ($errorCount -gt 0) {
    throw "typed adapter boundary audit failed with $errorCount error(s)"
}
