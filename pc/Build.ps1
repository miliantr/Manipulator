# Build both desktop tools. Simulator's MuJoCo libraries are built by simulator/Build.ps1.
param([switch]$Test)
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$csc=Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$flags=@('/nologo','/warnaserror+','/optimize+','/codepage:65001','/r:System.Windows.Forms.dll',
    '/r:System.Drawing.dll',"$PSScriptRoot\BaseLimits.cs","$PSScriptRoot\BenchPlan.cs")
$control=@("$PSScriptRoot\AngleRecorder.cs","$PSScriptRoot\TrialCapture.cs")
$analysis=@('/r:System.Web.Extensions.dll',"/resource:$PSScriptRoot\experiments\Report.html,Report.html",
    "$PSScriptRoot\experiments\Program.cs","$PSScriptRoot\experiments\Trials.cs","$PSScriptRoot\experiments\Analysis.cs")
& $csc /target:winexe "/out:$root\Manipulator Control.exe" @flags @control
if($LASTEXITCODE){throw 'Control build failed'}
& $csc /target:winexe /platform:x64 "/out:$root\Trajectories.exe" @flags @analysis
if($LASTEXITCODE){throw 'Analysis build failed'}
if($Test){
    $work=Join-Path $env:TEMP ('Trials-'+[guid]::NewGuid().ToString('N'))
    New-Item -ItemType Directory -Path $work |Out-Null
    & $csc /target:exe /platform:x64 /main:BenchTests "/out:$work\BenchTests.exe" @flags @control @analysis "$PSScriptRoot\experiments\tests\BenchTests.cs"
    if($LASTEXITCODE){throw 'Test build failed'}
    & "$work\BenchTests.exe" $root $work
    if($LASTEXITCODE){throw 'Tests failed'}
}
