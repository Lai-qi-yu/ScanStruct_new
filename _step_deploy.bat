@echo off
setlocal enabledelayedexpansion

set DEPLOY_DIR=E:\fnCode\Qt_Code_Git\ScanStruct\out\deploy\ScanStruct-Release
set BUILD_DIR=E:\fnCode\Qt_Code_Git\ScanStruct\out\build\release\ScanStruct
set REPO_ROOT=E:\fnCode\Qt_Code_Git\ScanStruct

echo === 复制 MSVC 运行时 ===
set VCREDIST=C:\Program Files\Microsoft Visual Studio\18\Professional\VC\Redist\MSVC\14.50.35710\x64\Microsoft.VC145.CRT
copy "%VCREDIST%\vcruntime140.dll" "%DEPLOY_DIR%\" >nul & echo vcruntime140.dll
copy "%VCREDIST%\vcruntime140_1.dll" "%DEPLOY_DIR%\" >nul & echo vcruntime140_1.dll
copy "%VCREDIST%\msvcp140.dll" "%DEPLOY_DIR%\" >nul & echo msvcp140.dll
copy "%VCREDIST%\msvcp140_1.dll" "%DEPLOY_DIR%\" >nul & echo msvcp140_1.dll
copy "%VCREDIST%\msvcp140_2.dll" "%DEPLOY_DIR%\" >nul & echo msvcp140_2.dll
copy "%VCREDIST%\vccorlib140.dll" "%DEPLOY_DIR%\" >nul & echo vccorlib140.dll
copy "%VCREDIST%\concrt140.dll" "%DEPLOY_DIR%\" >nul & echo concrt140.dll
copy "%VCREDIST%\mfc140u.dll" "%DEPLOY_DIR%\" >nul & echo mfc140u.dll

echo === 复制 OpenCV ===
copy "D:\opencv_4.8.0\opencv\build\x64\vc16\bin\opencv_world480.dll" "%DEPLOY_DIR%\" >nul
echo opencv_world480.dll

echo === 复制相机 SDK ===
copy "E:\fnCode\Interface_design\E_EM_HS\SDK\bin\MVGigE.dll" "%DEPLOY_DIR%\" >nul & echo MVGigE.dll
copy "E:\fnCode\Interface_design\E_EM_HS\SDK\bin\MVCamProptySheet.dll" "%DEPLOY_DIR%\" >nul & echo MVCamProptySheet.dll
copy "E:\fnCode\Interface_design\E_EM_HS\SDK\bin\MVTickDlg.dll" "%DEPLOY_DIR%\" >nul & echo MVTickDlg.dll

echo === 复制 额外依赖 ===
copy "%BUILD_DIR%\cyusbserial.dll" "%DEPLOY_DIR%\" >nul & echo cyusbserial.dll

echo === 统计 ===
dir "%DEPLOY_DIR%" /b /a-d
powershell -NoProfile -Command "(Get-ChildItem '%DEPLOY_DIR%' -Recurse | Measure-Object Length -Sum).Sum / 1MB | ForEach-Object { Write-Host ('总大小: {0:N2} MB' -f $_) }"

echo === 打包完成 ===
