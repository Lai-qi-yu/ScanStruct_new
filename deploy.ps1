<#
.SYNOPSIS
  ScanStruct 应用打包脚本 — 收集所有运行时依赖到 deploy 目录
.DESCRIPTION
  1. 创建 deploy 目录
  2. 复制 exe
  3. 运行 windeployqt 部署 Qt 依赖
  4. 复制 OpenCV / 相机 SDK / cyusbserial DLL
#>

$ErrorActionPreference = "Stop"

$DeployDir = "$PSScriptRoot\out\deploy\ScanStruct"
$ReleaseDir = "$PSScriptRoot\out\build\release\ScanStruct"
$QtDir = "E:\Qt\Qt_install\6.7.3\msvc2022_64"
$OpenCVBin = "D:\opencv_4.8.0\opencv\build\x64\vc16\bin"
$CameraSDK = "E:\fnCode\Interface_design\E_EM_HS\SDK\bin"

# 清理旧部署
if (Test-Path $DeployDir) { Remove-Item $DeployDir -Recurse -Force }
New-Item -ItemType Directory -Path $DeployDir -Force | Out-Null

# 1. 复制 exe
Copy-Item "$ReleaseDir\ScanStruct.exe" $DeployDir

# 2. windeployqt
$env:PATH = "$QtDir\bin;$env:PATH"
& windeployqt --dir $DeployDir --release --no-translations --no-opengl-sw "$DeployDir\ScanStruct.exe"

# 3. 复制 OpenCV DLLs
Copy-Item "$OpenCVBin\opencv_world480.dll" $DeployDir
Copy-Item "$OpenCVBin\opencv_videoio_ffmpeg480_64.dll" $DeployDir
Copy-Item "$OpenCVBin\opencv_videoio_msmf480_64.dll" $DeployDir

# 4. 复制相机 SDK DLLs
Copy-Item "$CameraSDK\MVGigE.dll" $DeployDir
Copy-Item "$CameraSDK\MVCamProptySheet.dll" $DeployDir
Copy-Item "$CameraSDK\MVTickDlg.dll" $DeployDir

# 5. 复制 cyusbserial.dll (Cypress USB-Serial I2C 桥接)
Copy-Item "$ReleaseDir\cyusbserial.dll" $DeployDir

Write-Host "Deploy complete: $DeployDir" -ForegroundColor Green
