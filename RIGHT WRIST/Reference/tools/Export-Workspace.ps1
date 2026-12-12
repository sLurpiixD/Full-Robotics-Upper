param(
    [string]$OutputPath,
    [switch]$IncludeBackups,
    [switch]$IncludeObj,
    [switch]$IncludeVs
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem

$workspace = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$dist = Join-Path $workspace 'Dist'
if (-not (Test-Path $dist)) {
    New-Item -ItemType Directory -Path $dist -Force | Out-Null
}

if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    $stamp = Get-Date -Format 'yyyyMMdd_HHmmss'
    $OutputPath = Join-Path $dist "ROBOTICS_WORKSPACE_$stamp.zip"
}
$OutputPath = [System.IO.Path]::GetFullPath($OutputPath)
$outputDir = Split-Path -Parent $OutputPath
if (-not (Test-Path $outputDir)) {
    New-Item -ItemType Directory -Path $outputDir -Force | Out-Null
}
if (Test-Path $OutputPath) {
    Remove-Item -LiteralPath $OutputPath -Force
}

Write-Host "Workspace: $workspace"
Write-Host "Archive:   $OutputPath"
Write-Host "Excluding: Backups=$(-not $IncludeBackups), obj=$(-not $IncludeObj), .vs=$(-not $IncludeVs), Dist"

$zip = [System.IO.Compression.ZipFile]::Open($OutputPath, [System.IO.Compression.ZipArchiveMode]::Create)
$count = 0
try {
    $files = Get-ChildItem -LiteralPath $workspace -Recurse -File -Force
    foreach ($file in $files) {
        $relative = $file.FullName.Substring($workspace.Length).TrimStart('\')
        $segments = $relative -split '\\'

        if ($file.FullName -eq $OutputPath) { continue }
        if ($segments -contains 'Dist') { continue }
        if (-not $IncludeBackups -and $segments -contains 'Backups') { continue }
        if (-not $IncludeObj -and $segments -contains 'obj') { continue }
        if (-not $IncludeVs -and $segments -contains '.vs') { continue }
        if ($segments -contains '.git') { continue }

        [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
            $zip,
            $file.FullName,
            $relative,
            [System.IO.Compression.CompressionLevel]::Optimal) | Out-Null
        $count++
    }
}
finally {
    $zip.Dispose()
}

$sizeMb = [Math]::Round((Get-Item -LiteralPath $OutputPath).Length / 1MB, 1)
Write-Host "Added $count files."
Write-Host "Created $OutputPath ($sizeMb MB)"
