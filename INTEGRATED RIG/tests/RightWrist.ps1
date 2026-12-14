# Run in Windows PowerShell after building the Debug solution. No serial connection.
param([string]$exe = 'bin/Demos/KinectRig.exe')
Push-Location (Join-Path $PSScriptRoot '..')
try {
$ErrorActionPreference='Stop'
Add-Type -AssemblyName System.Numerics
$a=[Reflection.Assembly]::LoadFrom((Resolve-Path $exe).Path)
$t=$a.GetType('robotics_control.RightWristModule')
function Check-WristTargets {
foreach($pair in @(@(0,0),@(20,0),@(-20,0),@(65,0),@(-80,0),@(0,25),@(0,-50))){
$p=$pair[0]*[math]::PI/180
$y=$pair[1]*[math]::PI/180
$s=[robotics_control.MainJoints]::new()
$s.ElbowRValid=$s.WristRValid=$s.HandRValid=$s.HandTipRValid=$s.ThumbRValid=$true
$s.ElbowR=[Numerics.Vector3]::new(-0.25,0,2)
$s.WristR=[Numerics.Vector3]::new(0,0,2)
$s.ThumbR=[Numerics.Vector3]::new(0,.06,2)
$s.HandR=[Numerics.Vector3]::new(.09,0,2)
$s.HandTipR=[Numerics.Vector3]::new(.18,0,2)
$m=[Activator]::CreateInstance($t,$true)
if(!$m.Calibrate($s)){throw 'calibration'}
$d=[Numerics.Vector3]::new(([math]::Cos($p)*[math]::Cos($y)),[math]::Sin($y),[math]::Sin($p))
$s.HandR=[Numerics.Vector3]::new(($d.X*.09),($d.Y*.09),(2+$d.Z*.09))
$s.HandTipR=[Numerics.Vector3]::new(($d.X*.18),($d.Y*.18),(2+$d.Z*.18))
$s.ThumbR=$s.WristR+[Numerics.Vector3]::new((-.06*[math]::Sin($y)),(.06*[math]::Cos($y)),0)
$v=[single[]]::new(19)
$ok=[bool[]]::new(19)
if(!$m.Solve($s,$v,$ok)){throw $m.LastStatus}
if(!$ok[15] -or !$ok[16] -or ($ok.Where({$_})).Count -ne 2){throw 'channel scope'}
$x=[robotics_control.RobotConfig]::ToServo([robotics_control.RobotConfig]::Servos[15],$v[15])
$z=[robotics_control.RobotConfig]::ToServo([robotics_control.RobotConfig]::Servos[16],$v[16])
if([math]::Abs($x-[math]::Max(40,[math]::Min(160,90-$pair[0]))) -gt 0.01 -or [math]::Abs($z-[math]::Max(72,[math]::Min(130,90-$pair[1]))) -gt 0.01){throw "bad $pair -> $x $z"}
$s.ThumbRValid=$false
if($m.Solve($s,$v,[bool[]]::new(19))){throw 'thumb loss'}
$s.ThumbRValid=$true
if(!$m.Solve($s,$v,[bool[]]::new(19))){throw 'recovery'}
}
"PASS $exe $profileName"
}
foreach($profileName in 'defaults','Default Configs/Servo/Main-Default-Servo.xml'){
if($profileName -ne 'defaults'){$msg='';if(![robotics_control.RobotConfig]::LoadFromFile((Resolve-Path $profileName).Path,[ref]$msg)){throw $msg}}
Check-WristTargets
}
} finally { Pop-Location }
