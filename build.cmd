@echo off
setlocal
set "DEPTH_MODEL=%~dp0build\generated\depthAssets\depth_anything_v2_small.onnx"
powershell.exe -NoProfile -Command "$ErrorActionPreference = 'Stop'; if (-not (Test-Path -LiteralPath $env:DEPTH_MODEL -PathType Leaf)) { Write-Host 'Depth Anything V2 model not found. Download it using the curl command in README.md.'; exit 1 }; if ((Get-FileHash -LiteralPath $env:DEPTH_MODEL -Algorithm SHA256).Hash -ne 'afb6a5c28f3b6bf1618c6e43f02073ef9dfdc70e937502d51603e57b0a1df10c') { Write-Host 'Depth Anything V2 model SHA-256 mismatch. Download it again using README.md.'; exit 1 }; Write-Host 'Depth Anything V2 model verified.'"
if errorlevel 1 exit /b 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0build.ps1"
exit /b %errorlevel%
