# Builds dist\ScreamSim: the simulator as a program that needs nothing installed, with the robots
# and the field beside it as ordinary files. Copy that folder (or dist\ScreamSim.zip) to another
# Windows computer and run ScreamSim.exe.
#
#   powershell -ExecutionPolicy Bypass -File package.ps1 [-Godot <path to the Godot console exe>]
#
# Needs, on this computer only: the Godot 4.7.2 .NET editor, its export templates
# (%APPDATA%\Godot\export_templates\4.7.2.stable.mono) and the .NET SDK.
param(
    [string]$Godot = "$env:USERPROFILE\Documents\Godot_v4.7.2-stable_mono_win64\Godot_v4.7.2-stable_mono_win64_console.exe"
)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$out = Join-Path $root 'dist\ScreamSim'

if (-not (Test-Path $Godot)) { throw "Godot not found at $Godot. Pass -Godot <path>." }
if (Test-Path $out) { Remove-Item $out -Recurse -Force }
New-Item -ItemType Directory -Force $out | Out-Null

# The program. Godot writes ScreamSim.exe and a data_* folder holding the .NET runtime and the simulator's own code.
$export = Start-Process -FilePath $Godot -ArgumentList '--headless', '--path', "`"$root\app`"", '--export-release', '"Windows Desktop"', "`"$out\ScreamSim.exe`"" `
    -Wait -PassThru -NoNewWindow -RedirectStandardOutput "$root\dist\export.log" -RedirectStandardError "$root\dist\export.err"
if (-not (Test-Path "$out\ScreamSim.exe") -or -not (Test-Path "$out\data_*")) { throw "Export failed (exit $($export.ExitCode)). See dist\export.log and dist\export.err." }

# The robots and the field: plain files, found beside the program.
Copy-Item (Join-Path $root 'robots') $out -Recurse
Copy-Item (Join-Path $root 'fields') $out -Recurse

# What a robot project needs to talk to the simulator: the vendordep, and the bridge library as a
# Maven folder, with a script that puts the library where Gradle looks for it.
$kit = Join-Path $out 'robot-code'
New-Item -ItemType Directory -Force $kit | Out-Null
Copy-Item (Join-Path $root 'bridge\ScreamSim.json') $kit
$maven = "$env:USERPROFILE\.m2\repository\com\teamscreamrobotics"
if (-not (Test-Path $maven)) { throw "The bridge is not published. Run 'gradlew publishToMavenLocal' in bridge\ first." }
New-Item -ItemType Directory -Force "$kit\maven\com" | Out-Null
Copy-Item $maven "$kit\maven\com" -Recurse
Set-Content -Path "$kit\Install bridge.bat" -Encoding ASCII -Value @'
@echo off
rem Puts the ScreamSim bridge library where Gradle looks for it (your own Maven folder).
xcopy /E /I /Y "%~dp0maven" "%USERPROFILE%\.m2\repository" >nul
if errorlevel 1 (echo Could not copy the bridge. & pause & exit /b 1)
echo The ScreamSim bridge is installed. Now copy ScreamSim.json into your robot project's vendordeps folder.
pause
'@

Copy-Item (Join-Path $root 'README.md') "$out\README.md"
Set-Content -Path "$out\HOW TO RUN.txt" -Encoding UTF8 -Value @'
ScreamSim
=========

Run ScreamSim.exe. Nothing needs installing for the simulator itself. Windows may warn that the
program is from an unknown publisher the first time: choose "More info", then "Run anyway".

Keep everything in this folder together:

  ScreamSim.exe                    the simulator
  data_ScreamSimApp_windows_x86_64 its code and the .NET runtime (do not rename)
  robots\                          one folder per robot: robot.json, model.json and meshes\
  fields\                          the field and its AprilTags
  robot-code\                      what a robot project needs to connect (below)

To add a robot from another computer, copy its folder into robots\. It appears in the list the
next time the simulator starts.

Driving a robot needs its robot code running on the same computer, which needs WPILib and the
robot project, as usual. To connect a robot project to the simulator on this computer:

  1. Run "robot-code\Install bridge.bat" once.
  2. Copy robot-code\ScreamSim.json into the robot project's vendordeps folder, if it is not
     there already. The project's build.gradle must list mavenLocal() under repositories.
  3. In VS Code run "WPILib: Simulate Robot Code". The simulator connects by itself.

README.md has the rest: the Robot.java lines a new project needs, the keys, and robot.json.
'@

$zip = Join-Path $root 'dist\ScreamSim.zip'
if (Test-Path $zip) { Remove-Item $zip -Force }
Compress-Archive -Path $out -DestinationPath $zip
$size = (Get-ChildItem $out -Recurse -File | Measure-Object Length -Sum).Sum / 1MB
"Packaged {0:F0} MB in {1}, zipped as {2} ({3:F0} MB)" -f $size, $out, $zip, ((Get-Item $zip).Length / 1MB)
