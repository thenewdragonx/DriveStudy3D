# Run with PowerShell: .\scripts\build-windows.ps1 -QtRoot C:\Qt\6.11.2\msvc2022_64
param(
 [Parameter(Mandatory=$true)][string]$QtRoot,
 [ValidateSet("cpu","cuda")][string]$Mode="cpu",
 [switch]$Smoke
)
$ErrorActionPreference = "Stop"
function Run([string]$Exe, [string[]]$Arguments) {
 & $Exe @Arguments
 if ($LASTEXITCODE -ne 0) { throw "$Exe failed: $LASTEXITCODE" }
}
$QtRoot = (Resolve-Path -LiteralPath $QtRoot).Path
if (!(Test-Path (Join-Path $QtRoot "lib/cmake/Qt6/Qt6Config.cmake"))) { throw "Qt 6.11 prefix not found" }
Push-Location (Join-Path $PSScriptRoot "..")
try {
 $cuda = if ($Mode -eq "cuda") {"ON"} else {"OFF"}
 $build="build/windows-$Mode"; $dist=Join-Path (Get-Location) "dist/windows-$Mode"
 Run cmake @("-S",".","-B",$build,"-G","Visual Studio 17 2022","-A","x64","-DCMAKE_PREFIX_PATH=$QtRoot","-DBUILD_GUI=ON","-DENABLE_CUDA=$cuda","-DREQUIRE_CUDA=$cuda","-DCMAKE_CUDA_ARCHITECTURES=75;86")
 Run cmake @("--build",$build,"--config","Release","--parallel")
 Run ctest @("--test-dir",$build,"-C","Release","--output-on-failure")
 Run cmake @("--install",$build,"--config","Release","--prefix",$dist)
 $exe=Join-Path $dist "bin/DriveStudy3D.exe"
 Run (Join-Path $QtRoot "bin/windeployqt.exe") @("--release","--no-translations",$exe)
 if ($Smoke) { Run $exe @("--gl-smoke-test") }
 Write-Host "Simulator: $exe"
} finally { Pop-Location }
