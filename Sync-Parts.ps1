# Run from the central clone. Preview is the default. No push, merge or build.
[CmdletBinding()]
param(
    [ValidateSet('LeftElbow')] [string]$Part = 'LeftElbow',
    [string]$SourceClone,
    [ValidatePattern('^[0-9a-f]{40}$')] [string]$Apply
)
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false
function Invoke-CheckedGit {
    $result = & git @args
    if ($LASTEXITCODE -ne 0) { throw "Git failed ($LASTEXITCODE). Check repository access and branch." }
    $result
}
function Test-RepoUrl([string]$Url, [string]$Repo) {
    $urlBase = $Url -replace '\.git$',''
    return $urlBase -in @("https://github.com/$Repo","git@github.com:$Repo","ssh://git@github.com/$Repo")
}
function Assert-CleanInbox {
    if (Invoke-CheckedGit status --porcelain --untracked-files=normal) {
        throw 'Working tree has changes. Commit or save them before syncing.'
    }
    if ((Invoke-CheckedGit hash-object --no-filters -- $target) -ne $last.blob) {
        throw 'Local inbox differs from its recorded source. Resolve it with the integrator.'
    }
}
Push-Location -LiteralPath $PSScriptRoot
$temp = $null
try {
    $root = (Get-Location).Path
    $peer = 'KillWasHere/robotics-kinect-rig'
    $central = 'sLurpiixD/Full-Robotics-Upper'
    if (!(Test-RepoUrl (Invoke-CheckedGit remote get-url origin) $central)) {
        throw 'Run this script in the Full-Robotics-Upper repository.'
    }
    $name = '20_LeftElbow-inverse-kinematics.cs'
    $active = "INTEGRATED RIG/src/Rig/individual-parts/LeftElbow/$name"
    $source = "ALL PARTS CODE/$active"
    $target = "LEFT ELBOW/Incoming/$name"
    $receipt = 'LEFT ELBOW/Incoming/source.json'
    $last = Get-Content -Raw -LiteralPath $receipt | ConvertFrom-Json
    if ($last.revision -notmatch '^[0-9a-f]{40}$' -or $last.blob -notmatch '^[0-9a-f]{40}$') {
        throw 'Invalid inbox receipt.'
    }
    if ($Apply) { Assert-CleanInbox }
    if ($SourceClone) {
        $repo = (Resolve-Path -LiteralPath $SourceClone).Path
        if (!(Test-RepoUrl (Invoke-CheckedGit -C $repo remote get-url origin) $peer)) {
            throw 'SourceClone must be the Left Elbow group repository.'
        }
        $ref = 'refs/heads/main'
    } else {
        $repo = $root
        $ref = 'refs/remotes/left-elbow/main'
        # Fetch a single branch by URL. Never trust a renamed local remote.
        Invoke-CheckedGit fetch --no-tags --no-recurse-submodules "https://github.com/$peer.git" "refs/heads/main:$ref"
    }
    $rev = Invoke-CheckedGit -C $repo rev-parse --verify "$ref^{commit}"
    if ($Apply -and $Apply -ne $rev) { throw 'Source moved. Preview the new revision first.' }
    $entry = Invoke-CheckedGit -C $repo ls-tree $rev -- $source
    if ($entry -notmatch '^100644 blob ([0-9a-f]{40})\s') { throw 'Expected a regular LeftElbow source file.' }
    $blob = $Matches[1]
    Write-Host "LeftElbow source $rev, blob $blob"
    if ($blob -eq $last.blob) {
        Assert-CleanInbox
        Write-Host 'Inbox is current. No integration or branch change performed.'
        return
    }
    Invoke-CheckedGit -C $repo merge-base --is-ancestor $last.revision $rev
    $previous = Invoke-CheckedGit -C $repo rev-parse --verify "$($last.revision):$source"
    if ($previous -ne $last.blob) { throw 'Recorded source history mismatch. Review manually.' }
    $prefix = 'ALL PARTS CODE/INTEGRATED RIG/'
    $other = @(Invoke-CheckedGit -C $repo diff --name-only --no-renames $last.revision $rev -- $prefix |
        Where-Object { $_ -ne $source })
    if ($other.Count) {
        Write-Warning "Other rig files changed and will be excluded. Review dependencies before integration."
        $other | ForEach-Object { Write-Host "  $_" }
    }
    Invoke-CheckedGit -C $repo diff --no-ext-diff --no-textconv $last.revision $rev -- $source
    if (!$Apply) {
        Write-Host "Preview only. To stage on a new branch, repeat with -Apply $rev"
        return
    }
    if ((Invoke-CheckedGit branch --show-current) -ne 'main') { throw 'Start an import from clean central main.' }
    if ((Invoke-CheckedGit rev-parse HEAD) -ne (Invoke-CheckedGit rev-parse refs/remotes/origin/main)) {
        throw 'Update central main first.'
    }
    # Read a single Git blob verbatim, without executing anything in the other repository.
    $temp = [IO.Path]::GetTempFileName()
    $proc = New-Object Diagnostics.Process
    $proc.StartInfo.FileName = (Get-Command git.exe).Source
    $proc.StartInfo.Arguments = "cat-file blob $blob"
    $proc.StartInfo.WorkingDirectory = $repo
    $proc.StartInfo.UseShellExecute = $false
    $proc.StartInfo.RedirectStandardOutput = $true
    $stream = [IO.File]::Create($temp)
    try {
        [void]$proc.Start()
        $proc.StandardOutput.BaseStream.CopyTo($stream)
        $proc.WaitForExit()
        if ($proc.ExitCode) { throw 'Source read failed.' }
    } finally { $stream.Dispose(); $proc.Dispose() }
    if ((Invoke-CheckedGit hash-object --no-filters -- $temp) -ne $blob) { throw 'Blob mismatch.' }
    Assert-CleanInbox
    $branch = "left-elbow/import-$($rev.Substring(0,12))"
    Invoke-CheckedGit switch -c $branch
    [IO.File]::Copy($temp, (Join-Path $root $target), $true)
    [ordered]@{revision=$rev;blob=$blob} | ConvertTo-Json | Set-Content -Encoding ascii -LiteralPath $receipt
    Invoke-CheckedGit add -- $target $receipt
    Write-Host "Review git diff --cached on $branch. Commit and push only to origin. Leave integration to the assigned reviewer."
} finally {
    if ($temp) { Remove-Item -LiteralPath $temp -ErrorAction SilentlyContinue }
    Pop-Location
}
