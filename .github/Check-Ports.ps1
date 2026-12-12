param([string[]]$Paths = @())

# Documentation alone does not require a solver port.
$Paths = @($Paths | Where-Object { $_ -notmatch '\.md$' })
$modules = @{
    'RIGHT WRIST' = 'RightWrist'
    'RIGHT ELBOW' = 'RightElbow'
    'RIGHT SHOULDER' = 'RightShoulder'
    'LEFT WRIST' = 'LeftWrist'
    'LEFT ELBOW' = 'LeftElbow'
    'LEFT SHOULDER' = 'LeftShoulder'
    'WHOLE NECK' = 'Neck'
}
foreach ($group in $modules.Keys) {
    $module = $modules[$group]
    if (($Paths -like "$group/*") -and !($Paths -like "INTEGRATED RIG/src/Rig/individual-parts/$module/*.cs")) {
        Write-Output "::warning::$group changed without a matching $module C# change. Review the port or explain why it is unnecessary."
    }
}
