#requires -Version 5.1
<#
G2 report organizer v2. Run from the project root.
Default: dry run. -Apply: one-pass preflight, copy, SHA256 verify, delete source.
No robot commands. No source code, models, MD, or dataset changes.
#>
[CmdletBinding()]
param([string]$ProjectRoot = $PSScriptRoot, [switch]$Apply)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
function Category([string]$name) {
    $n = $name.ToLowerInvariant()
    if ($n -match '^91_g2_right_o10_.*_(report|trace|summary|poses)_\d{8}_\d{6}\.(txt|csv|json)$') {
        if ($n -match 'large_arc') { return '04_o10\large_arc' }
        if ($n -match 'product_contact') { return '04_o10\product_contact' }
        if ($n -match 'product_grasp') { return '04_o10\product_grasp' }
        if ($n -match 'product_(prepare|pregrasp)') { return '04_o10\product_prepare' }
        if ($n -match 'visible_motion|joint_motion|hand_demo') { return '04_o10\joint_motion' }
        return '04_o10\status_probe'
    }
    if ($n -notmatch '_report\.json$') { return $null }
    if ($n -match '^head_joint') { return '03_g2_motion\head' }
    if ($n -match 'yolo.*(pick|grasp|lift)|(?:pick|grasp|lift).*yolo|closed_loop|^g2_standalone_yolo_.*pick') { return '05_integration' }
    if ($n -match 'yolo|product_angle|product_center') { return '01_vision_yolo' }
    if ($n -match 'orientation_probe|camera|depth|_tf_') { return '02_depth_tf' }
    if ($n -match 'g2_pick|g2_safe|g2_balanced|pregrasp|right_arm|joint_waypoint|joint_chain|tcp|ik_validation|workspace|dry_run') { return '03_g2_motion\right_arm' }
    return $null
}
if (-not (Test-Path -LiteralPath $ProjectRoot -PathType Container)) { throw "Project not found: $ProjectRoot" }
$ProjectRoot = (Resolve-Path -LiteralPath $ProjectRoot).ProviderPath
$reportRoot = Join-Path $ProjectRoot 'reports'
$mode = if ($Apply) { 'APPLY' } else { 'DRY_RUN' }
$stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
$logRoot = if ($Apply) { Join-Path $reportRoot '_organization' } else { Join-Path $env:TEMP 'G2_report_organization_preview' }
New-Item -ItemType Directory -Force -Path $logRoot | Out-Null
$manifest = Join-Path $logRoot ("migration_{0}_{1}.csv" -f $mode,$stamp)
$summary = Join-Path $logRoot ("summary_{0}_{1}.txt" -f $mode,$stamp)
$items = @()
foreach ($file in @(Get-ChildItem -LiteralPath $ProjectRoot -File -Force | Sort-Object Name)) {
    $cat = Category $file.Name
    if ($null -eq $cat) { continue }
    $items += [pscustomobject]@{ File=$file; Destination=(Join-Path (Join-Path $reportRoot $cat) $file.Name); Category=$cat }
}
$rows = New-Object 'System.Collections.Generic.List[object]'
# Preflight: fail closed if ANY destination exists, source disappears, or two sources share destination.
$destinations = @{}
foreach ($item in $items) {
    $key = $item.Destination.ToLowerInvariant()
    if ($destinations.ContainsKey($key)) { throw "Duplicate destination: $($item.Destination)" }
    $destinations[$key] = $true
    if (Test-Path -LiteralPath $item.Destination) { throw "Destination exists. No files moved: $($item.Destination)" }
}
Write-Host "Mode: $mode | Selected: $($items.Count) | Project: $ProjectRoot"
foreach ($item in $items) {
    $src = $item.File.FullName; $dst = $item.Destination
    $before = ''; $after = ''; $status = 'DRY_RUN'; $note = ''
    try {
        if ($Apply) {
            if (-not (Test-Path -LiteralPath $src -PathType Leaf)) { throw 'Source missing' }
            $before = (Get-FileHash -LiteralPath $src -Algorithm SHA256).Hash
            $dir = Split-Path -Parent $dst
            New-Item -ItemType Directory -Force -Path $dir | Out-Null
            if (Test-Path -LiteralPath $dst) { throw 'Destination appeared after preflight' }
            # Copy first: original stays intact until SHA256 comparison succeeds.
            Copy-Item -LiteralPath $src -Destination $dst -ErrorAction Stop
            $after = (Get-FileHash -LiteralPath $dst -Algorithm SHA256).Hash
            if ($before -cne $after) { throw 'SHA256 mismatch. Source retained.' }
            if ((Get-Item -LiteralPath $src).Length -ne (Get-Item -LiteralPath $dst).Length) { throw 'Size mismatch. Source retained.' }
            Remove-Item -LiteralPath $src -ErrorAction Stop
            $status = 'MOVED_VERIFIED'
        }
    } catch {
        $status = 'ERROR'; $note = $_.Exception.Message
    }
    $rows.Add([pscustomobject]@{Time=(Get-Date -Format 's'); Mode=$mode; Source=$src; Destination=$dst; Bytes=$item.File.Length; SHA256_Before=$before; SHA256_After=$after; Status=$status; Note=$note})
    # Persist after each item to make interruption recoverable/auditable.
    $rows | Export-Csv -LiteralPath $manifest -NoTypeInformation -Encoding UTF8
    Write-Host "[$status] $($item.File.Name) -> $($item.Category)"
    if ($status -eq 'ERROR') { throw "STOPPED: $note. Source preserved unless deletion itself failed. Inspect $manifest" }
}
if ($items.Count -eq 0) { 'Time,Mode,Source,Destination,Bytes,SHA256_Before,SHA256_After,Status,Note' | Set-Content -LiteralPath $manifest -Encoding UTF8 }
$success = @($rows | Where-Object Status -eq 'MOVED_VERIFIED').Count
$lines = @("Mode: $mode", "Project: $ProjectRoot", "Selected: $($items.Count)", "Moved verified: $success", "Manifest: $manifest", "No Python/MD/models/datasets moved.")
$lines | Set-Content -LiteralPath $summary -Encoding UTF8
Write-Host "Manifest: $manifest" -ForegroundColor Green
Write-Host "Summary: $summary" -ForegroundColor Green
if (-not $Apply) { Write-Host 'DRY_RUN only; no project files moved.' }
else { Write-Host 'Finished. Check manifest and source-code report paths before Git Push.' }
