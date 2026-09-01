# ScanStruct — Agent Notes

## 语言
只用中文回答我

## What This Is
Windows desktop app for 3D structured-light scanning: camera/projector calibration, DLP3010 pattern projection (via DLPC347x + Cypress USB-Serial I2C bridge), data collection, phase unwrapping, point-cloud reconstruction, and bolt detection. Single CMake executable target, C++17, Qt 6.

Root `CMakeLists.txt` is a shim — just `add_subdirectory("ScanStruct")`. Real build config is in `ScanStruct/CMakeLists.txt`.

## Build

**Prerequisites (all Windows-only):**
- Qt 6.7.3+ (msvc2022_64) — `QTDIR` env var or hardcoded in `CMakeUserPresets.json` as `E:/Qt/Qt_install/6.7.3/msvc2022_64`
- OpenCV 4.8.0 — hardcoded path `D:/opencv_4.8.0/opencv/build/` in `ScanStruct/CMakeLists.txt` (Debug: `opencv_world480d.lib`, Release: `opencv_world480.lib`)
- MSVC 2022 with Ninja generator (x64)
- 相机 SDK: `E_EM_HS/`（已 vendored 到 `ScanStruct/E_EM_HS/`）
- 投影仪参考 SDK: `F:\实验室相机驱动\DLPC-API-1.12`（TI 官方 DLPC-API 1.12 源码参考，BSD-3-Clause，Release 2026-02-27）。本仓库 vendored 的 `ScanStruct/dlpc347x/` 中 `dlpc34xx.c/.h`、`dlpc_common.c/.h`、`dlpc_common_private.h`、`dlpc347x_internal_patterns.c/.h` 与 v1.12 `api/` 字节级一致；`cypress_i2c.c/.h` 是在 TI 官方 `samples/cypress_i2c.c` 基础上深度定制（诊断 log、动态从机地址、WriteThenRead、传输状态追踪、连接重试）。v1.12 的双控制器文件 `dlpc34xx_dual.*` / `dlpc347x_dual_internal_patterns.*` 未 vendored，未来升级 DLP4710 大视场时可直接取用

**Configure & Build:**
```
cmake --preset Debug-x64
cmake --build out/build/debug
```
Use `Release-x64` preset for release builds (binary dir: `out/build/release`).

Built exe lives at `out/build/<config>/ScanStruct/ScanStruct.exe` (CMake nests under the project subdir).

**Run tests:**
```
cmake --build out/build/debug --target boltDetectionTest detectionRoiConfigTest
ctest --test-dir out/build/debug
```
Test targets: `boltDetectionTest`, `detectionRoiConfigTest`, `motorProtocolTest`. CTest is wired in `ScanStruct/CMakeLists.txt` via `enable_testing()`（根目录 CTestTestfile 不含测试，需进 `out/build/debug/ScanStruct` 子目录或直接跑测试 exe）。

**Deploy:**
```
deploy.bat [Debug|Release]      # REM 默认 Release
```
Hardcoded Qt/OpenCV paths inside `deploy.bat` / `deploy.ps1` mirror the build config — update both when relocating. `cyusbserial.dll` 会在 CMake `POST_BUILD` 步骤自动拷到输出目录。

## Architecture
All source lives under `ScanStruct/`. Filenames are camelCase.

**Hardware & acquisition:**
- `mainwindow` — Qt MainWindow, wires all components, holds `BoardConfig` and capture session state
- `cameraLink` — Industrial camera via E_EM_HS SDK (MVGigE)
- `projLink` — DLP3010 projector via Cypress USB-Serial I2C bridge (`dlpc347x/` + `cyusbserial/cyusbserial.lib`). LUT max capacity = 64 (`getLutMaxCapacity()`)；实际 structured-light 流程目前只用前 24 个 pattern + 1 张白图
- `syncWorker` — Orchestrates camera+projector capture sequences with 10ms `QTimer` state machine: IDLE → PROJECTING → WAITING_STABLE → CAPTURING → DONE
- `captureController` — Acquisition flow controller (`CaptureSessionConfig` includes `useStreamFrame`, `grayscale`, etc.)
- `imageSaveWorker` — Async image saving

**Rail (导轨多位置扫描):**
- `motorLink` — STM32 步进电机串口协议封装（QSerialPort 全异步命令队列）。协议纯函数在 `MotorProtocol` 命名空间（`takeLines`/`classifyResponse`/`parseStatusLine`/`isEchoLine`，有单测）。运动完成靠轮询 `status`（busy 位），无主动通知
- `motorDialog` — 电机手动控制对话框（连接/点动/绝对移动/设原点/回零/停止/速度）
- `railScanController` — 全自动多位置扫描状态机：移动→稳定→触发 SyncWorker 采集→写 `rail_pos.txt`→下一位置。扫描期间 `MainWindow::onSyncFinished` 最先转交给它（不弹模态框）
- `railScanDialog` — 扫描参数+进度对话框（非模态 show()，规避 SyncWorker 模态循环重入）

**Calibration & reconstruction:**
- `camera_cal` / `projector_cal` — OpenCV-based calibration (camera intrinsics, projector via camera corners + phase)
- `phase_unwrap` — Three-frequency heterodyne unwrap, modulation mask, `PhaseDenoise` post-processing
- `plane_geometry` — RANSAC/LSQ plane fitting, point-plane distance, angle, outlier rejection. Shared geometry layer
- `reconstructionPipeline` — Triangulation and dense point cloud
- `mainwindow` also drives triangulation / dense reconstruction / calibration-board center extraction directly (not all logic is in dedicated service classes)

**Detection (consolidated module):**
- `boltDetection` — Image-side circle localization + point-cloud analysis: verticality (PCA axis vs. camera Z), top/base plane fit, height-diff measurement. Input is `BoltDetectionInput {topPlanePoints, basePlanePoints, heightMeasurePoints}` → `BoltDetectionResult`
- `detectionPage` / `detectionWorkflow` — Detection UI and flow orchestration；detectionPage 支持多位置模式（`setMultiPositionData`）：位置下拉切换白图/ROI，逐位置 `executeFromMap` 后按 offset 平移结果点并跨位置统一汇总
- `detectionRoiConfig` / `roiImageLabel` — ROI configuration; custom `QLabel` with overlay/mask/circle detection visualization

**Viewers & UI:**
- `parameterSetting` — 参数设置面板 (calibration board & capture params, "辅助框" toggle overlays `detection_roi.xml` ROI)
- `burnDialog` — DLP3010 firmware flash utility (用 `ProjectorLink::buildFirmware` / `uploadFirmware`)
- `projectorSettingsDialog` — DLP3010 standalone settings (LED current, trigger mode, splash image …)
- `pointcloudviewer` — OpenGL point cloud display
- `imagepreviewwindow` / `reprojectchartwindow` / `calibboardheatmap` / `calibboardpointcloudviewer` — Calibration review UIs
- `uiHelpers` — UI utilities

**Vendored inside `ScanStruct/`** (not in a `3rdparty/` subdir):
- `E_EM_HS/` — Camera SDK (.lib + .h, headers under `include/`, libs under `lib/`); `MVCamProptySheet.dll` / `MVGigE.dll` / `MVTickDlg.dll` 在 repo 根目录，需要随应用一起部署
- `cyusbserial/` — Cypress USB-Serial 库（`cyusbserial.lib` + `cyusbserial.dll`，投影仪 I2C 桥接）
- `dlpc347x/` — DLPC347x 控制源（来自 `F:\实验室相机驱动\DLPC-API-1.12`，基于 TI DLPC-API 1.12 官方源码）：`dlpc34xx.c/.h`、`dlpc_common.c/.h`、`dlpc_common_private.h`、`dlpc347x_internal_patterns.c/.h`、`cypress_i2c.c/.h`

## Gotchas
- OpenCV path and QTDIR are hardcoded — edit `ScanStruct/CMakeLists.txt` and `CMakeUserPresets.json` to match your install locations
- `cyusbserial.dll` is copied to output dir by `POST_BUILD` (CMake `add_custom_command`)；`E_EM_HS` 的三个 DLL (`MVCamProptySheet.dll` / `MVGigE.dll` / `MVTickDlg.dll`) 在 repo 根目录，部署时需要手动复制到 `deploy/ScanStruct/` 或 EXE 同级目录
- The app requires physically connected hardware (camera + DLP projector) for most functionality
- `qt.cmake` provides `qt_standard_project_setup()` shim for Qt < 6.3 (AUTOMOC/AUTOUIC/AUTORCC)
- `BoardConfig` defaults in `boardConfig.h`: asymmetric circle grid, 7×9, 3mm pitch, projector/camera 分辨率以 `boardConfig.h` 当前默认为准（DLP3010 为 1280×720，DLP4500 大视场 912×1140 被注释）, 1200×1600 camera, 20 groups, white image at index 24, exposure 24000μs, gain 8.0, LED current 150/150/150 (R/G/B), modThreshold 0.0, stableDelayMs 80
- `generate_patterns.py` (repo root) — generates `patterns/`. Frequencies [70, 64, 59], V+H dual direction, 分辨率由脚本 `WIDTH`/`HEIGHT` 决定（应与 `boardConfig.h` 投影仪分辨率一致）；24 fringe + 1 white = 25 BMPs。`patterns/` 目录存在时 `deploy.bat` 会自动复制到 `deploy/ScanStruct/patterns/`
- **No blocking dialogs (QMessageBox, etc.) during SyncWorker timer-based operations** — the 10ms `m_stepTimer` fires during modal event loops, causing re-entrant calls and heap corruption (`this = 0xFFFFFFFFFFFFFFFF`). Log-only in error signals; show result dialogs only after the sequence completes (in `onSyncFinished`)
- `detection_roi.xml` lives in the `calib/` subdirectory of the project; `MainWindow::calibFolder()` returns this subdir of the selected project directory (multi-group reconstruction shares one ROI config)
- **导轨电机是软件原点（脉冲计数，掉电丢失）**：固件不用限位开关归零，上电后必须手动把导轨移到机械限位再执行 `origin` 设原点，否则绝对定位/`home` 都不可信
- **`rail_pos.txt` 约定**：导轨扫描每个批次目录写 `pos_mm=X.XXX`；多位置重建只认带此文件的批次目录，无文件报错跳过（防静默错位）
- **导轨轴向是世界系假设（v1 可配置 X/Y/Z + 符号）**：相机/投影仪固定、物体平移 → 点云按 `-(pos_i-pos_0)·û` 纯平移拼接；若导轨与世界系轴不平行会错位，合并后须目视检查。多位置检测 ROI 存 `calib/detection_roi_pos<N>.xml`（N=批次序号 1..），单位置沿用 `detection_roi.xml`
- `WIN32_EXECUTABLE` is set, so the app has no console window by default. For debug output, use `qDebug()` (see below) — not `std::cout`/`printf`
- 投影仪 LUT 上限 (`getLutMaxCapacity()` 返回 64) ≠ 实际能稳定烧录的 pattern 数。`loadAllFlashImages(24)` + 白图索引 24 是当前结构光流程的约定（与 `BoardConfig::whiteImageIndex` 同步），不要随意改

## 测试与调试输出
诊断和调试信息直接输出到终端用 `qDebug()`，不要打印到 `text_log` 控件中。

## Git 提交规则
每完成一点修改后，帮我执行一次 git commit 到本地仓库，commit message 要简洁描述本次修改内容。不推送到远程，仅本地提交。
