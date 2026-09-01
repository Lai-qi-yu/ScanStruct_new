<#
.SYNOPSIS
  ScanStruct Debug 版本打包脚本
.DESCRIPTION
  收集所有运行时依赖到 deploy 目录（Debug 模式）
#>

$ErrorActionPreference = "Stop"

$DeployDir = "$PSScriptRoot\out\deploy\ScanStruct-debug"
$DebugDir = "$PSScriptRoot\out\build\debug\ScanStruct"
$QtDir = "E:\Qt\Qt_install\6.7.3\msvc2022_64"
$OpenCVBin = "D:\opencv_4.8.0\opencv\build\x64\vc16\bin"
$CameraSDK = "E:\fnCode\Interface_design\E_EM_HS\SDK\bin"

if (Test-Path $DeployDir) { Remove-Item $DeployDir -Recurse -Force }
New-Item -ItemType Directory -Path $DeployDir -Force | Out-Null

# 1. 复制 exe + pdb
Copy-Item "$DebugDir\ScanStruct.exe" $DeployDir
Copy-Item "$DebugDir\ScanStruct.pdb" $DeployDir

# 2. windeployqt (debug 模式)
$env:PATH = "$QtDir\bin;$env:PATH"
& windeployqt --dir $DeployDir --debug --no-translations --no-opengl-sw "$DeployDir\ScanStruct.exe"

# 3. OpenCV debug DLLs
Copy-Item "$OpenCVBin\opencv_world480d.dll" $DeployDir
Copy-Item "$OpenCVBin\opencv_videoio_msmf480_64d.dll" $DeployDir

# 4. 相机 SDK DLLs (无 debug 版，复用 release)
Copy-Item "$CameraSDK\MVGigE.dll" $DeployDir
Copy-Item "$CameraSDK\MVCamProptySheet.dll" $DeployDir
Copy-Item "$CameraSDK\MVTickDlg.dll" $DeployDir

# 5. hidapi.dll + FlashDeviceParameters.txt
Copy-Item "$DebugDir\hidapi.dll" $DeployDir
Copy-Item "$DebugDir\FlashDeviceParameters.txt" $DeployDir

Write-Host "Debug deploy complete: $DeployDir" -ForegroundColor Green
