# Optional developer build. Simulator.exe needs neither PowerShell nor Python to run.
param([string]$Wheel, [switch]$Test, [string]$Toolchain='C:\msys64\clang64\bin')
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$csc=Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$wpf=Join-Path (Split-Path -Path $csc -Parent) 'WPF'
$work=Join-Path $env:TEMP ('ArmSim-'+[guid]::NewGuid().ToString('N'))
$resources=Join-Path $work 'pc\simulator'
New-Item -ItemType Directory -Path $resources -Force | Out-Null
if($Wheel){
    if((Get-FileHash -LiteralPath $Wheel).Hash -ne '11F3F6154AA7F72F5929F150800C7098904F91EB0B7CDEFACB6FDF7EDD3704F8'){
        throw 'Expected mujoco-3.3.7-cp313-cp313-win_amd64.whl from PyPI'
    }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [IO.Compression.ZipFile]::ExtractToDirectory((Resolve-Path -LiteralPath $Wheel).Path,$work)
    Push-Location -LiteralPath $work
    try {
        & "$Toolchain\gendef.exe" 'mujoco\mujoco.dll'
        if($LASTEXITCODE){throw 'gendef failed'}
        & "$Toolchain\dlltool.exe" -d mujoco.def -D mujoco.dll -l libmujoco.a -m i386:x86-64
        if($LASTEXITCODE){throw 'dlltool failed'}
        & "$Toolchain\clang++.exe" -std=c++17 -Wall -Wextra -Werror -O2 -shared -static "-I$work\mujoco\include" "$PSScriptRoot\Physics.cpp" "$root\Kinematics.cpp" "$work\libmujoco.a" -o "$work\ArmPhysics.dll"
        if($LASTEXITCODE){throw 'C++ build failed'}
        Copy-Item -LiteralPath "$work\ArmPhysics.dll","$work\mujoco\mujoco.dll" -Destination $PSScriptRoot
    } finally {Pop-Location}
}
$flags=@('/nologo','/warnaserror+','/platform:x64','/optimize+','/codepage:65001','/r:System.Xaml.dll',"$root\pc\BaseLimits.cs",
    "/r:$wpf\WindowsBase.dll","/r:$wpf\PresentationCore.dll","/r:$wpf\PresentationFramework.dll",
    "/resource:$PSScriptRoot\Panel.xaml,Panel.xaml","$PSScriptRoot\Scene.cs","$PSScriptRoot\Simulator.cs","$PSScriptRoot\Transfer.cs")
if($Test){
    Copy-Item -Path "$PSScriptRoot\*.dll","$PSScriptRoot\*.mesh","$PSScriptRoot\*.xml" -Destination $resources
    & $csc /target:exe /main:Regression "/out:$work\Regression.exe" @flags "$PSScriptRoot\tests\Regression.cs"
    if($LASTEXITCODE){throw 'Test build failed'}
    & "$work\Regression.exe"
    if($LASTEXITCODE){throw 'Tests failed'}
}
& $csc /target:winexe "/out:$root\Simulator.exe" @flags
if($LASTEXITCODE){throw 'C# build failed'}
Write-Output "OK $root\Simulator.exe"
