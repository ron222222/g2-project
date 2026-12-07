#requires -Version 5.1
<#
G2 report organizer. Default = read-only Dry Run.
Examples:
  powershell -NoProfile -ExecutionPolicy Bypass -File .\G2_Organize_Reports.ps1
  powershell -NoProfile -ExecutionPolicy Bypass -File .\G2_Organize_Reports.ps1 -Apply
  powershell -NoProfile -ExecutionPolicy Bypass -File .\G2_Organize_Reports.ps1 -Apply -IncludeRuntimeLogs
No Python files, MD files, datasets, weights, training runs, or images are moved.
#>
[CmdletBinding()]
param(
    [string]$ProjectRoot = 'C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping',
    [switch]$Apply,
    [switch]$IncludeRuntimeLogs
)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Get-Category([string]$name) {
    $n = $name.ToLowerInvariant()
    # Restrict to report artifacts, not arbitrary JSON or CSV assets.
    if ($n -match '^91_g2_right_o10_.*_(report|trace|summary|poses)_\d{8}_\d{6}\.(txt|csv|json)$') {
        if ($n -match 'large_arc') { return '04_o10\large_arc' }
        if ($n -match 'product_(prepare|pregrasp|grasp|contact)') { return '04_o10\product_prepare' }
        if ($n -match 'visible_motion|joint_motion|hand_demo') { return '04_o10\joint_motion' }
        return '04_o10\status_probe'
    }
    if ($n -match '^python3\.10\.log\.info\.' -or $n -eq 'python3.10.info') { return 'runtime_logs' }
    if ($n -notmatch '\.json$' -or $n -notmatch 'report') { return $null }
    if ($n -match 'product_(center|xyz)|pose_debug|orientation_probe|pregrasp_plan|tcp_pregrasp_plan') { return '02_depth_tf' }
    if ($n -match 'yolo|product_angle|standalone_yolo|g2_v8[0-9]|g2_v90') { return '01_vision_yolo' }
    if ($n -match 'gripper|tcp|pregrasp|ik_|waypoint|joint_chain|right_arm|motion|workspace|head_joint|g2_pick|g2_safe|g2_balanced|dry_run') { return '03_g2_arm' }
    return $null # Ambiguous: review manually, never guess.
}

if (-not (Test-Path -LiteralPath $ProjectRoot -PathType Container)) {
    throw "Project directory not found: $ProjectRoot"
}
$ProjectRoot = (Resolve-Path -LiteralPath $ProjectRoot).ProviderPath
$reportRoot = Join-Path $ProjectRoot 'reports'
$mode = if ($Apply) { 'APPLY' } else { 'DRY_RUN' }
$stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
# Dry Run must not write anything inside the project.
$logRoot = if ($Apply) { Join-Path $reportRoot '_organization' } else { Join-Path $env:TEMP 'G2_report_organization_preview' }
New-Item -ItemType Directory -Force -Path $logRoot | Out-Null
$manifestPath = Join-Path $logRoot ("migration_{0}_{1}.csv" -f $mode, $stamp)
$summaryPath = Join-Path $logRoot ("summary_{0}_{1}.txt" -f $mode, $stamp)
$rows = New-Object 'System.Collections.Generic.List[object]'
$files = @(Get-ChildItem -LiteralPath $ProjectRoot -File -Force | Sort-Object Name)
$selected = @($files | Where-Object {
    $cat = Get-Category $_.Name
    ($null -ne $cat) -and ($IncludeRuntimeLogs -or $cat -ne 'runtime_logs')
})
Write-Host "Mode: $mode" -ForegroundColor Cyan
Write-Host "Project: $ProjectRoot"
Write-Host "Root files scanned: $($files.Count); selected: $($selected.Count)"
foreach ($file in $selected) {
    $category = Get-Category $file.Name
    $targetDir = Join-Path $reportRoot $category
    $destination = Join-Path $targetDir $file.Name
    $status = 'PLANNED'; $before = ''; $after = ''; $message = ''
    try {
        if (Test-Path -LiteralPath $destination) {
            $status = 'SKIPPED_DEST_EXISTS'
            $message = 'Destination already exists; no overwrite or rename.'
        } elseif (-not $Apply) {
            $status = 'DRY_RUN'
        } else {
            # SHA256 before move; check source still present and destination still absent.
            $before = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash
            if (Test-Path -LiteralPath $destination) { throw 'Destination appeared during operation.' }
            New-Item -ItemType Directory -Force -Path $targetDir | Out-Null
            Move-Item -LiteralPath $file.FullName -Destination $destination -ErrorAction Stop
            $after = (Get-FileHash -LiteralPath $destination -Algorithm SHA256).Hash
            if ($before -cne $after) {
                $status = 'HASH_MISMATCH'
                $message = 'CRITICAL: source/destination hash mismatch; stop and inspect.'
            } else {
                $status = 'MOVED_VERIFIED'
            }
        }
    } catch {
        $status = 'ERROR'
        $message = $_.Exception.Message
    }
    $rows.Add([pscustomobject]@{
        Timestamp = (Get-Date -Format 's'); Mode = $mode; Source = $file.FullName
        Destination = $destination; Bytes = $file.Length; SHA256_Before = $before
        SHA256_After = $after; Status = $status; Note = $message
    })
    Write-Host ("[{0}] {1} -> {2}" -f $status, $file.Name, $category)
    if ($status -in @('ERROR','HASH_MISMATCH')) {
        # Persist the manifest even if we must stop immediately.
        $rows | Export-Csv -LiteralPath $manifestPath -NoTypeInformation -Encoding UTF8
        throw "Stopped on $($file.Name): $message. Manifest: $manifestPath"
    }
}
if ($rows.Count -gt 0) {
    $rows | Export-Csv -LiteralPath $manifestPath -NoTypeInformation -Encoding UTF8
} else {
    'Timestamp,Mode,Source,Destination,Bytes,SHA256_Before,SHA256_After,Status,Note' | Set-Content -LiteralPath $manifestPath -Encoding UTF8
}
$counts = @($rows | Group-Object Status | ForEach-Object { "{0}: {1}" -f $_.Name, $_.Count })
$summary = @(
    "Mode: $mode", "Project: $ProjectRoot", "Root files scanned: $($files.Count)",
    "Selected files: $($selected.Count)", "Include runtime logs: $([bool]$IncludeRuntimeLogs)",
    "Manifest: $manifestPath", "", 'Status counts:'
) + $counts
$summary | Set-Content -LiteralPath $summaryPath -Encoding UTF8
Write-Host "`nManifest: $manifestPath" -ForegroundColor Green
Write-Host "Summary: $summaryPath" -ForegroundColor Green
if (-not $Apply) { Write-Host 'Dry Run complete. No project files or directories changed.' -ForegroundColor Yellow }
else { Write-Host 'Apply finished. Inspect manifest before Git Push. Existing source-code report paths are NOT changed.' -ForegroundColor Yellow }
