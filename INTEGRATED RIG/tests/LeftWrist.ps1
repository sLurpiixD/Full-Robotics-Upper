# Offline only. Run with Windows PowerShell after building KinectRig.sln in Debug.
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Numerics
$root = Split-Path $PSScriptRoot
$asm = [Reflection.Assembly]::LoadFrom((Join-Path $root 'bin\Demos\placeholder\KinectRigPlaceholder.exe'))
$body = $asm.GetType('robotics_control.PlaceholderVerification').GetMethod('CanonicalBody',[Reflection.BindingFlags]'Static,NonPublic')
$profile = [robotics_control.DemoScopes]::Compose([robotics_control.DemoScope]::All, @([robotics_control.DemoJoint]::LeftWrist))
$servos = [robotics_control.RobotConfig]::Servos
function New-WristPose {
    $s = $body.Invoke($null,$null)
    $s.WristLValid = $s.ElbowLValid = $s.HandLValid = $s.HandTipLValid = $s.ThumbLValid = $true
    $s.WristL = [Numerics.Vector3]::new(0,0,2)
    $s.HandL = [Numerics.Vector3]::new(.08,0,2)
    $s.HandTipL = [Numerics.Vector3]::new(.16,0,2)
    $s.ThumbL = [Numerics.Vector3]::new(0,.05,2)
    $s.ElbowL = [Numerics.Vector3]::new(-.25,0,2)
    return $s
}
function Test-WristPose([double]$flex,[double]$dev,[int]$pitch,[int]$yaw) {
    $s = New-WristPose
    $ik = [robotics_control.IkSolver]::new()
    $ik.Calibrate($s)
    $f = $flex * [Math]::PI / 180
    $d = $dev * [Math]::PI / 180
    $s.ElbowL = [Numerics.Vector3]::new((-.25*[Math]::Cos($f)*[Math]::Cos($d)),(.25*[Math]::Sin($d)),(2+.25*[Math]::Sin($f)))
    $previous = [single[]](1..19)
    $ok = $false
    $r = $ik.Solve($s,$previous,$profile,[ref]$ok)
    # Left shoulder angles are computed internally for any left arm scope.
    # Only the two wrist outputs may be selected for transmission.
    foreach ($i in 0..16) {
        if ($profile.Sends($i) -or ($i -notin 8,9,10 -and ($r.SolvedChannels[$i] -or $r.Angles[$i] -ne $previous[$i]))) { throw "Unrelated channel $i changed" }
    }
    foreach ($i in 17,18) {
        $expected = @($pitch,$yaw)[$i-17]
        $target = [robotics_control.RobotConfig]::ToServo($servos[$i],$r.Angles[$i])
        if (!$r.SolvedChannels[$i] -or [Math]::Abs($target-$expected) -gt .01) { throw "Channel $i got $target expected $expected" }
    }
    $s.HandL = [Numerics.Vector3]::new(-.08,0,2)
    $held = $ik.Solve($s,$r.Angles,$profile,[ref]$ok)
    if ($held.SolvedChannels[17] -or $held.SolvedChannels[18] -or $held.Angles[17] -ne $pitch -or $held.Angles[18] -ne $yaw) { throw 'Palm contradiction' }
}
$neutral = [robotics_control.IkSolver]::NeutralAngles()
if ($neutral[17] -ne 90 -or $neutral[18] -ne 90) { throw 'First-frame neutral' }
Test-WristPose 0 0 90 90
$msg = ''
if (![robotics_control.RobotConfig]::LoadFromFile((Join-Path $root 'Default Configs\Servo\Main-Default-Servo.xml'),[ref]$msg)) { throw $msg }
Test-WristPose 0 0 90 90
Test-WristPose 30 0 128 90
Test-WristPose 0 15 90 105
Test-WristPose -45 0 40 90
Test-WristPose 65 0 160 90
Test-WristPose 0 -50 90 50
Test-WristPose 0 40 90 118
$s = New-WristPose
$ik = [robotics_control.IkSolver]::new()
$ik.Calibrate($s)
$record = $ik.CaptureCalibration()
$other = [robotics_control.IkSolver]::new()
if (!$other.RestoreCalibration($record) -or !$other.LeftWristIsCalibrated) { throw 'V12 neutral restore' }
$record.WristLeftThumbFrame = $false
$null = $other.RestoreCalibration($record)
if ($other.LeftWristIsCalibrated) { throw 'Stale palm offset' }
$ok = $false
$all = [robotics_control.DemoScopes]::Current
$r = $ik.Solve($s,$null,$all,[ref]$ok)
if (!$r.SolvedChannels[17] -or !$r.SolvedChannels[18]) { throw 'Missing full rig channels' }
$s.ThumbLValid = $false
$held = $ik.Solve($s,$r.Angles,$all,[ref]$ok)
if ($held.SolvedChannels[17] -or $held.SolvedChannels[18]) { throw 'Missing thumb' }
foreach ($i in 5,6,7,11,12,15,16) {
    if ($held.SolvedChannels[$i] -ne $r.SolvedChannels[$i] -or [Math]::Abs($r.Angles[$i]-$held.Angles[$i]) -gt .01) { throw "Right channel $i changed" }
}
'PASS: left wrist mapping, limits, loss, calibration and right arm isolation'
