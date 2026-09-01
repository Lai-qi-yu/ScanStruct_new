#include "reconstructionPipeline.h"
#include "projector_cal.h"
#include "phase_unwrap.h"

#include <QFileInfo>
#include <QDebug>
#include <QElapsedTimer>

#include <cmath>
#include <algorithm>
#include <future>

namespace {
constexpr bool kPerfDiag = true;

QString findBmp(const QString &folder, int index)
{
    QString padded = QString("%1/%2.bmp").arg(folder).arg(index, 2, 10, QChar('0'));
    if (QFileInfo::exists(padded)) return padded;
    QString unpadded = QString("%1/%2.bmp").arg(folder).arg(index);
    if (QFileInfo::exists(unpadded)) return unpadded;
    return padded;
}
} // anonymous namespace

// =========== CalibrationData ===========

bool CalibrationData::loadFromXml(const QString &xmlPath)
{
    cv::FileStorage fs(xmlPath.toStdString(), cv::FileStorage::READ);
    if (!fs.isOpened()) return false;

    fs["Hc"] >> Hc; fs["Hp"] >> Hp; fs["Kc"] >> Kc;
    fs["distCoeffs"] >> distCoeffs; fs["Kp"] >> Kp;
    int w = 0, h = 0;
    fs["prjWidth"] >> w; fs["prjHeight"] >> h;
    if (w > 0 && h > 0) { prjWidth = w; prjHeight = h; }
    fs.release();

    if (Hc.empty() || Hp.empty() || Kc.empty() || Kp.empty()) return false;

    Hc.convertTo(Hc, CV_64F); Hp.convertTo(Hp, CV_64F);
    Kc.convertTo(Kc, CV_64F);
    if (!distCoeffs.empty()) distCoeffs.convertTo(distCoeffs, CV_64F);
    else distCoeffs = cv::Mat::zeros(1, 5, CV_64F);
    Kp.convertTo(Kp, CV_64F);

    if (Hc.rows != 3 || Hc.cols != 4 || Hp.rows != 3 || Hp.cols != 4) return false;
    if (std::abs(Hc.at<double>(0, 0)) < 1e-6 || std::isnan(Hc.at<double>(0, 0))) return false;

    return true;
}

// =========== Triangulation ===========

bool ReconstructionPipeline::triangulatePoint(double uc, double vc, double up, double vp,
                                                const double Hc[12], const double Hp[12],
                                                double &X, double &Y, double &Z)
{
    double a[4][3], b[4];

    a[0][0] = uc * Hc[8]  - Hc[0]; a[0][1] = uc * Hc[9]  - Hc[1]; a[0][2] = uc * Hc[10] - Hc[2];
    b[0]    = Hc[3] - uc * Hc[11];

    a[1][0] = vc * Hc[8]  - Hc[4]; a[1][1] = vc * Hc[9]  - Hc[5]; a[1][2] = vc * Hc[10] - Hc[6];
    b[1]    = Hc[7] - vc * Hc[11];

    a[2][0] = up * Hp[8]  - Hp[0]; a[2][1] = up * Hp[9]  - Hp[1]; a[2][2] = up * Hp[10] - Hp[2];
    b[2]    = Hp[3] - up * Hp[11];

    a[3][0] = vp * Hp[8]  - Hp[4]; a[3][1] = vp * Hp[9]  - Hp[5]; a[3][2] = vp * Hp[10] - Hp[6];
    b[3]    = Hp[7] - vp * Hp[11];

    double ATA[3][3] = {};
    double ATb[3] = {};
    for (int i = 0; i < 4; ++i) {
        for (int r = 0; r < 3; ++r) {
            ATb[r] += a[i][r] * b[i];
            for (int c = r; c < 3; ++c)
                ATA[r][c] += a[i][r] * a[i][c];
        }
    }
    ATA[1][0] = ATA[0][1];
    ATA[2][0] = ATA[0][2];
    ATA[2][1] = ATA[1][2];

    double det =
        ATA[0][0] * (ATA[1][1] * ATA[2][2] - ATA[1][2] * ATA[2][1])
      - ATA[0][1] * (ATA[1][0] * ATA[2][2] - ATA[1][2] * ATA[2][0])
      + ATA[0][2] * (ATA[1][0] * ATA[2][1] - ATA[1][1] * ATA[2][0]);

    if (std::abs(det) < 1e-18) return false;

    double invDet = 1.0 / det;

    double dx0 = ATb[0] * (ATA[1][1] * ATA[2][2] - ATA[1][2] * ATA[2][1])
               - ATA[0][1] * (ATb[1] * ATA[2][2] - ATA[1][2] * ATb[2])
               + ATA[0][2] * (ATb[1] * ATA[2][1] - ATA[1][1] * ATb[2]);

    double dx1 = ATA[0][0] * (ATb[1] * ATA[2][2] - ATA[1][2] * ATb[2])
               - ATb[0] * (ATA[1][0] * ATA[2][2] - ATA[1][2] * ATA[2][0])
               + ATA[0][2] * (ATA[1][0] * ATb[2] - ATb[1] * ATA[2][0]);

    double dx2 = ATA[0][0] * (ATA[1][1] * ATb[2] - ATb[1] * ATA[2][1])
               - ATA[0][1] * (ATA[1][0] * ATb[2] - ATb[1] * ATA[2][0])
               + ATb[0] * (ATA[1][0] * ATA[2][1] - ATA[1][1] * ATA[2][0]);

    X = dx0 * invDet;
    Y = dx1 * invDet;
    Z = dx2 * invDet;

    if (std::isnan(X) || std::isnan(Y) || std::isnan(Z)) return false;
    if (std::isinf(X) || std::isinf(Y) || std::isinf(Z)) return false;
    return true;
}

// =========== Private Helpers ===========

void ReconstructionPipeline::loadPatternGroups(const QString &folder,
                                                  const cv::Rect &cropRect,
                                                  std::vector<cv::Mat> &imagesV70,
                                                  std::vector<cv::Mat> &imagesV64,
                                                  std::vector<cv::Mat> &imagesV59,
                                                  std::vector<cv::Mat> &imagesH70,
                                                  std::vector<cv::Mat> &imagesH64,
                                                  std::vector<cv::Mat> &imagesH59)
{
    QStringList files_V70, files_V64, files_V59;
    QStringList files_H70, files_H64, files_H59;

    for (int i = 0; i < 4; ++i)   files_V70 << findBmp(folder, i);
    for (int i = 4; i < 8; ++i)   files_V64 << findBmp(folder, i);
    for (int i = 8; i < 12; ++i)  files_V59 << findBmp(folder, i);
    for (int i = 12; i < 16; ++i) files_H70 << findBmp(folder, i);
    for (int i = 16; i < 20; ++i) files_H64 << findBmp(folder, i);
    for (int i = 20; i < 24; ++i) files_H59 << findBmp(folder, i);

    const bool doCrop = cropRect.width > 0 && cropRect.height > 0;

    auto loadImgs = [&doCrop, &cropRect](const QStringList &fls) {
        std::vector<cv::Mat> imgs;
        for (const QString &f : fls) {
            cv::Mat img = cv::imread(f.toStdString(), cv::IMREAD_GRAYSCALE);
            if (!img.empty()) {
                if (doCrop) {
                    cv::Rect safeCrop = cropRect & cv::Rect(0, 0, img.cols, img.rows);
                    img = img(safeCrop).clone();
                }
                imgs.push_back(img);
            }
        }
        return imgs;
    };

    imagesV70 = loadImgs(files_V70);
    imagesV64 = loadImgs(files_V64);
    imagesV59 = loadImgs(files_V59);
    imagesH70 = loadImgs(files_H70);
    imagesH64 = loadImgs(files_H64);
    imagesH59 = loadImgs(files_H59);
}

void ReconstructionPipeline::applyFilter(std::vector<cv::Mat> &images, int filterType)
{
    for (cv::Mat &img : images) {
        if (filterType == 1)
            cv::GaussianBlur(img, img, cv::Size(5, 5), 0);
        else if (filterType == 2)
            cv::medianBlur(img, img, 5);
        else if (filterType == 3)
            cv::bilateralFilter(img, img, 5, 75, 75);
    }
}

PhaseBundleResult ReconstructionPipeline::computePhaseBundle(
    const std::vector<cv::Mat> &imagesV70,
    const std::vector<cv::Mat> &imagesV64,
    const std::vector<cv::Mat> &imagesV59,
    const std::vector<cv::Mat> &imagesH70,
    const std::vector<cv::Mat> &imagesH64,
    const std::vector<cv::Mat> &imagesH59,
    const std::vector<int> &frequencies,
    const cv::Mat &phaseMask,
    double denoiseMaxDistance)
{
    PhaseBundleResult result;
    QElapsedTimer phaseTimer;
    phaseTimer.start();
    qint64 tWrappedV = 0, tWrappedH = 0, tHeteroV = 0, tHeteroH = 0, tDenoise = 0, tMod = 0, tCvt = 0;

    QElapsedTimer stepTimer;
    stepTimer.start();

    auto futV70 = std::async(std::launch::async, PhaseUnwrap::rasterDiagramPhaseWithMod, std::cref(imagesV70));
    auto futV64 = std::async(std::launch::async, PhaseUnwrap::rasterDiagramPhaseWithMod, std::cref(imagesV64));
    auto futV59 = std::async(std::launch::async, PhaseUnwrap::rasterDiagramPhaseWithMod, std::cref(imagesV59));
    auto futH70 = std::async(std::launch::async, PhaseUnwrap::rasterDiagramPhaseWithMod, std::cref(imagesH70));
    auto futH64 = std::async(std::launch::async, PhaseUnwrap::rasterDiagramPhaseWithMod, std::cref(imagesH64));
    auto futH59 = std::async(std::launch::async, PhaseUnwrap::rasterDiagramPhaseWithMod, std::cref(imagesH59));

    auto pmV70 = futV70.get();
    auto pmV64 = futV64.get();
    auto pmV59 = futV59.get();
    auto pmH70 = futH70.get();
    auto pmH64 = futH64.get();
    auto pmH59 = futH59.get();
    tWrappedV = stepTimer.elapsed() / 2;
    tWrappedH = tWrappedV;

    stepTimer.restart();
    std::vector<cv::Mat> phaseVAll = {pmV70.phase, pmV64.phase, pmV59.phase};
    std::vector<cv::Mat> phaseHAll = {pmH70.phase, pmH64.phase, pmH59.phase};
    auto futHV = std::async(std::launch::async, [&]() {
        cv::Mat tmp;
        PhaseUnwrap::heterodynePhase(phaseVAll, frequencies, tmp);
        return tmp;
    });
    auto futHH = std::async(std::launch::async, [&]() {
        cv::Mat tmp;
        PhaseUnwrap::heterodynePhase(phaseHAll, frequencies, tmp);
        return tmp;
    });
    result.phaV = futHV.get();
    result.phaH = futHH.get();
    tHeteroV = stepTimer.elapsed() / 2;
    tHeteroH = tHeteroV;

    if (result.phaV.empty() || result.phaH.empty()) {
        result.error = "相位解算失败";
        return result;
    }

    stepTimer.restart();
        auto futDenV = std::async(std::launch::async, PhaseDenoise::phaseDenoise, std::cref(result.phaV), denoiseMaxDistance, std::cref(phaseMask));
        auto futDenH = std::async(std::launch::async, PhaseDenoise::phaseDenoise, std::cref(result.phaH), denoiseMaxDistance, std::cref(phaseMask));
    result.phaV = futDenV.get();
    result.phaH = futDenH.get();
    tDenoise = stepTimer.elapsed();

    stepTimer.restart();
    if (result.phaV.type() != CV_64F) result.phaV.convertTo(result.phaV, CV_64F);
    if (result.phaH.type() != CV_64F) result.phaH.convertTo(result.phaH, CV_64F);
    tCvt = stepTimer.elapsed();

    stepTimer.restart();
    cv::Mat modSumV = pmV70.modulation + pmV64.modulation + pmV59.modulation;
    cv::Mat modSumH = pmH70.modulation + pmH64.modulation + pmH59.modulation;
    modSumV /= 3.0f;
    modSumH /= 3.0f;
    cv::min(modSumV, modSumH, result.modulation);
    tMod = stepTimer.elapsed();

    result.width = result.phaV.cols;
    result.height = result.phaV.rows;
    result.ok = true;

    if constexpr (kPerfDiag) {
        qDebug() << "[性能] computePhaseBundle耗时:" << phaseTimer.elapsed() << "ms"
                 << "包裹V:" << tWrappedV << "ms"
                 << "外差V:" << tHeteroV << "ms"
                 << "包裹H:" << tWrappedH << "ms"
                 << "外差H:" << tHeteroH << "ms"
                 << "去噪:" << tDenoise << "ms"
                 << "CV_64F转换:" << tCvt << "ms"
                 << "调制:" << tMod << "ms";
    }

    return result;
}

void ReconstructionPipeline::computeProjectedCoordinates(
    const cv::Mat &phaV, const cv::Mat &phaH,
    int prjWidth, int prjHeight,
    double freq,
    cv::Mat &projX, cv::Mat &projY)
{
    projX = phaV * prjWidth / (2.0 * CV_PI * freq);
    projY = phaH * prjHeight / (2.0 * CV_PI * freq);
}

void ReconstructionPipeline::mat3x4ToArray(const cv::Mat &mat, double arr[12])
{
    for (int i = 0; i < 12; ++i)
        arr[i] = mat.at<double>(i / 4, i % 4);
}

TriangulationResult ReconstructionPipeline::triangulatePointCloudMap(
    const CalibrationData &calib,
    const cv::Mat &phaV, const cv::Mat &phaH,
    const cv::Mat &modulation,
    const cv::Mat &projX, const cv::Mat &projY,
    const TriangulateParams &triParams,
    ProgressCallback progress)
{
    TriangulationResult result;
    int height = phaV.rows;
    int width = phaV.cols;

    result.pointCloudMap = cv::Mat(height, width, CV_32FC3,
        cv::Scalar(std::numeric_limits<float>::quiet_NaN(),
                   std::numeric_limits<float>::quiet_NaN(),
                   std::numeric_limits<float>::quiet_NaN()));

    // 坐标系说明：Hc 标定矩阵在原始畸变像素坐标系下求得（标定时 findCirclesGrid
    // 直接用原始图像角点），因此三角化直接使用原始像素坐标 (uc=x+cropOffsetX,
    // vc=y+cropOffsetY)，不做去畸变 remap，保证 Hc 与 uc/vc 坐标系一致。

    double HcArr[12], HpArr[12];
    mat3x4ToArray(calib.Hc, HcArr);
    mat3x4ToArray(calib.Hp, HpArr);

    int stepVal = 1;
    if (triParams.densityPercent < 100) {
        stepVal = static_cast<int>(std::round(std::sqrt(100.0 / triParams.densityPercent)));
        if (stepVal < 1) stepVal = 1;
    }

    double maxPhase = 2.0 * CV_PI * (phaV.cols > 0 ? triParams.maxFrequency : 0.0);
    bool useMask = !triParams.validMask.empty();

    const int cropOffsetX = (triParams.cropRect.width > 0 && triParams.fullImageSize.width > 0)
                            ? triParams.cropRect.x : 0;
    const int cropOffsetY = (triParams.cropRect.height > 0 && triParams.fullImageSize.height > 0)
                            ? triParams.cropRect.y : 0;

    QElapsedTimer loopTimer;
    loopTimer.start();

    int numThreads = std::max(1, (int)std::thread::hardware_concurrency() - 1);
    int chunkSize = (height + numThreads - 1) / numThreads;
    int actualThreads = 0;

    std::vector<ReconstructionDiagnostics> chunkDiags(numThreads);
    std::vector<std::vector<cv::Point3f>> chunkPoints(numThreads);
    std::vector<std::future<void>> futures;

    for (int c = 0; c < numThreads; ++c) {
        int yStart = c * chunkSize;
        int yEnd = std::min(yStart + chunkSize, height);
        if (yStart >= yEnd) break;
        actualThreads++;

        futures.push_back(std::async(std::launch::async, [&, c, yStart, yEnd]() {
            auto& diag = chunkDiags[c];
            auto& pts = chunkPoints[c];
            for (int y = yStart; y < yEnd; ++y) {
                const double* phaV_row = phaV.ptr<double>(y);
                const double* phaH_row = phaH.ptr<double>(y);
                const float* mod_row = modulation.ptr<float>(y);
                const double* projX_row = projX.ptr<double>(y);
                const double* projY_row = projY.ptr<double>(y);
                cv::Vec3f* pcMap_row = result.pointCloudMap.ptr<cv::Vec3f>(y);
                const uchar* mask_row = useMask ? triParams.validMask.ptr<uchar>(y) : nullptr;
                for (int x = 0; x < width; ++x) {
                    if (useMask && mask_row[x] == 0) { diag.maskedOut++; continue; }

                    double phaseV_val = phaV_row[x];
                    double phaseH_val = phaH_row[x];
                    float mod_val = mod_row[x];
                    diag.total++;

                    if (std::isnan(phaseV_val) || std::isnan(phaseH_val) || std::isnan(mod_val) ||
                        std::isinf(phaseV_val) || std::isinf(phaseH_val)) { diag.nanInf++; continue; }

                    if (phaseV_val <= 0.0 || phaseH_val <= 0.0) { diag.negPhase++; continue; }

                    if (mod_val < triParams.modThreshold) { diag.lowMod++; continue; }

                    if (phaseV_val > maxPhase || phaseH_val > maxPhase) { diag.highPhase++; continue; }

                    // 使用原始全图像素坐标（与 Hc 标定矩阵一致，裁剪时补回 cropRect 偏移）
                    double uc = static_cast<double>(x + cropOffsetX);
                    double vc = static_cast<double>(y + cropOffsetY);
                    double up = projX_row[x];
                    double vp = projY_row[x];

                    if (std::isnan(up) || std::isinf(up) || std::isnan(vp) || std::isinf(vp)) { diag.nanInf++; continue; }

                    double X, Y, Z;
                    if (!triangulatePoint(uc, vc, up, vp, HcArr, HpArr, X, Y, Z)) { diag.singular++; continue; }

                    if (Z < triParams.minZ || Z > triParams.maxZ) { diag.zOutOfRange++; continue; }

                    diag.valid++;
                    if ((y % stepVal == 0) && (x % stepVal == 0)) {
                        pts.emplace_back(static_cast<float>(X), static_cast<float>(Y), static_cast<float>(Z));
                    }
                    pcMap_row[x] = cv::Vec3f(
                        static_cast<float>(X), static_cast<float>(Y), static_cast<float>(Z));
                }
            }
        }));
    }

    for (int c = 0; c < actualThreads; ++c) {
        futures[c].get();
        if (progress) progress(static_cast<int>(40 + (c + 1) * 55.0 / actualThreads), QString("正在计算三维点云数据..."));
    }

    for (int c = 0; c < actualThreads; ++c) {
        const auto& diag = chunkDiags[c];
        result.diagnostics.total += diag.total;
        result.diagnostics.maskedOut += diag.maskedOut;
        result.diagnostics.nanInf += diag.nanInf;
        result.diagnostics.negPhase += diag.negPhase;
        result.diagnostics.lowMod += diag.lowMod;
        result.diagnostics.highPhase += diag.highPhase;
        result.diagnostics.singular += diag.singular;
        result.diagnostics.zOutOfRange += diag.zOutOfRange;
        result.diagnostics.valid += diag.valid;
        result.sampledPoints.insert(result.sampledPoints.end(),
            chunkPoints[c].begin(), chunkPoints[c].end());
    }

    if (progress) progress(95, QString("正在计算三维点云数据..."));

    if constexpr (kPerfDiag) {
        qDebug() << "[性能] 三角化行循环耗时:" << loopTimer.elapsed() << "ms" << "行数:" << height;
    }

    result.ok = !result.sampledPoints.empty();
    if (!result.ok)
        result.error = "未解算出有效的三维坐标";

    return result;
}

void ReconstructionPipeline::logDiagnostics(const ReconstructionDiagnostics &diag, const CalibrationData &calib,
                                             const cv::Mat &phaV, const cv::Mat &phaH, double freq)
{
    qDebug() << "[诊断] 总像素:" << diag.total + diag.maskedOut
             << "Mask跳过:" << diag.maskedOut
             << "参与:" << diag.total
             << "NaN/Inf:" << diag.nanInf
             << "负相位:" << diag.negPhase
             << "低调制:" << diag.lowMod
             << "超最大相位:" << diag.highPhase
             << "奇异矩阵:" << diag.singular
             << "Z超限:" << diag.zOutOfRange
             << "有效:" << diag.valid;

    double minV = 1e9, maxV = -1e9, minH = 1e9, maxH = -1e9;
    for (int i = 0; i < phaV.rows; ++i) {
        const double* rv = phaV.ptr<double>(i);
        const double* rh = phaH.ptr<double>(i);
        for (int j = 0; j < phaV.cols; ++j) {
            if (!std::isnan(rv[j])) { double v = rv[j]; if (v < minV) minV = v; if (v > maxV) maxV = v; }
            if (!std::isnan(rh[j])) { double h = rh[j]; if (h < minH) minH = h; if (h > maxH) maxH = h; }
        }
    }
    qDebug() << "[诊断] 相位范围 phaV:[" << (minV <= maxV ? QString::number(minV) : "nan")
             << "," << (minV <= maxV ? QString::number(maxV) : "nan")
             << "] phaH:[" << (minH <= maxH ? QString::number(minH) : "nan")
             << "," << (minH <= maxH ? QString::number(maxH) : "nan") << "]";
}

// =========== Full Reconstruction (on_btn_restruct_clicked) ===========

ReconstructionResult ReconstructionPipeline::reconstruct(
    const CalibrationData &calib,
    const QString &imageFolder,
    const ReconstructionParams &params,
    bool cacheIntermediate,
    ProgressCallback progress)
{
    ReconstructionResult result;
    QElapsedTimer totalTimer;
    totalTimer.start();
    qint64 tLoad = 0, tFilter = 0, tPhase = 0, tProjCoord = 0, tTriang = 0, tDiag = 0;

    QElapsedTimer stepTimer;
    stepTimer.start();
    std::vector<cv::Mat> imagesV70, imagesV64, imagesV59;
    std::vector<cv::Mat> imagesH70, imagesH64, imagesH59;

    const bool usePreload = params.preloadedImages && params.preloadedImages->size() == 24;
    if (usePreload) {
        const bool doCrop = params.cropRect.width > 0 && params.cropRect.height > 0;
        auto loadGroup = [&](int start) {
            std::vector<cv::Mat> imgs;
            for (int i = 0; i < 4; ++i) {
                cv::Mat img = (*params.preloadedImages)[start + i];
                if (doCrop) {
                    cv::Rect safeCrop = params.cropRect & cv::Rect(0, 0, img.cols, img.rows);
                    img = img(safeCrop).clone();
                }
                imgs.push_back(img);
            }
            return imgs;
        };
        imagesV70 = loadGroup(0);
        imagesV64 = loadGroup(4);
        imagesV59 = loadGroup(8);
        imagesH70 = loadGroup(12);
        imagesH64 = loadGroup(16);
        imagesH59 = loadGroup(20);
    } else {
        loadPatternGroups(imageFolder, params.cropRect,
                          imagesV70, imagesV64, imagesV59,
                          imagesH70, imagesH64, imagesH59);
    }
    tLoad = stepTimer.elapsed();
    if (progress) progress(5, QString::fromUtf8("已加载图像数据"));

    if (imagesV70.empty() || imagesV64.empty() || imagesV59.empty() ||
        imagesH70.empty() || imagesH64.empty() || imagesH59.empty()) {
        result.error = "图像加载不完整";
        return result;
    }

    if (params.filterType > 0) {
        stepTimer.restart();
        std::vector<cv::Mat>* allGroups[6] = {&imagesV70, &imagesV64, &imagesV59,
                                               &imagesH70, &imagesH64, &imagesH59};
        for (auto *group : allGroups)
            applyFilter(*group, params.filterType);
        tFilter = stepTimer.elapsed();
    }

    stepTimer.restart();
    PhaseBundleResult phase = computePhaseBundle(
        imagesV70, imagesV64, imagesV59,
        imagesH70, imagesH64, imagesH59,
        params.frequencies, params.validMask,
        params.phaseDenoiseMaxDistance);
    tPhase = stepTimer.elapsed();
    if (progress) progress(20, QString::fromUtf8("已完成相位解包裹"));

    if (!phase.ok) {
        result.error = phase.error;
        return result;
    }

    stepTimer.restart();
    double freq = params.frequencies[0];
    cv::Mat projX, projY;
    computeProjectedCoordinates(phase.phaV, phase.phaH, calib.prjWidth, calib.prjHeight, freq, projX, projY);
    tProjCoord = stepTimer.elapsed();
    if (progress) progress(40, QString::fromUtf8("已计算投影坐标"));

    if (cacheIntermediate) {
        result.phaV = phase.phaV.clone();
        result.phaH = phase.phaH.clone();
        result.projX = projX.clone();
        result.projY = projY.clone();
        result.modulation = phase.modulation.clone();
    }

    TriangulateParams triParams;
    triParams.modThreshold = params.modThreshold;
    triParams.minZ = params.minZ;
    triParams.maxZ = params.maxZ;
    triParams.densityPercent = params.densityPercent;
    triParams.validMask = params.validMask;
    triParams.cropRect = params.cropRect;
    triParams.fullImageSize = params.fullImageSize;
    if (!params.frequencies.empty()) {
        triParams.maxFrequency = static_cast<double>(*std::max_element(params.frequencies.begin(), params.frequencies.end()));
    }

    stepTimer.restart();
    TriangulationResult triResult = triangulatePointCloudMap(
        calib, phase.phaV, phase.phaH, phase.modulation,
        projX, projY, triParams, progress);
    tTriang = stepTimer.elapsed();

    if (!triResult.ok) {
        result.error = triResult.error;
        return result;
    }

    stepTimer.restart();
    logDiagnostics(triResult.diagnostics, calib, phase.phaV, phase.phaH, freq);
    tDiag = stepTimer.elapsed();

    result.pointCloudMap = triResult.pointCloudMap;
    result.sampledPoints = std::move(triResult.sampledPoints);
    result.ok = true;

    if constexpr (kPerfDiag) {
        qDebug() << "[性能] reconstruct总耗时:" << totalTimer.elapsed() << "ms"
                 << "读图:" << tLoad << "ms"
                 << "滤波:" << tFilter << "ms"
                 << "相位计算:" << tPhase << "ms"
                 << "投影坐标:" << tProjCoord << "ms"
                 << "三角化:" << tTriang << "ms"
                 << "诊断:" << tDiag << "ms"
                 << "sampledPoints:" << result.sampledPoints.size()
                 << " valid:" << triResult.diagnostics.valid;
    }

    return result;
}

// =========== Dense Reconstruction (reconstructDenseCloud) ===========

ReconstructionResult ReconstructionPipeline::reconstructDense(
    const CalibrationData &calib,
    const QString &imageFolder,
    double modThreshold,
    ProgressCallback progress)
{
    ReconstructionResult result;
    QElapsedTimer totalTimer;
    totalTimer.start();
    qint64 tLoad = 0, tPhase = 0, tProjCoord = 0, tTriang = 0, tDiag = 0;

    QElapsedTimer stepTimer;
    stepTimer.start();
    std::vector<cv::Mat> imagesV70, imagesV64, imagesV59;
    std::vector<cv::Mat> imagesH70, imagesH64, imagesH59;
    loadPatternGroups(imageFolder, cv::Rect(),
                      imagesV70, imagesV64, imagesV59,
                      imagesH70, imagesH64, imagesH59);
    tLoad = stepTimer.elapsed();

    if (imagesV70.empty() || imagesH70.empty()) {
        result.error = "图像加载不完整";
        return result;
    }

    stepTimer.restart();
    std::vector<int> frequencies = {70, 64, 59};
    PhaseBundleResult phase = computePhaseBundle(
        imagesV70, imagesV64, imagesV59,
        imagesH70, imagesH64, imagesH59,
        frequencies, cv::Mat(), 15.0);
    tPhase = stepTimer.elapsed();

    if (!phase.ok) {
        result.error = phase.error;
        return result;
    }

    stepTimer.restart();
    double freq = frequencies[0];
    cv::Mat projX, projY;
    computeProjectedCoordinates(phase.phaV, phase.phaH, calib.prjWidth, calib.prjHeight, freq, projX, projY);
    tProjCoord = stepTimer.elapsed();

    TriangulateParams triParams;
    triParams.modThreshold = modThreshold;
    triParams.minZ = -10.0;
    triParams.maxZ = 100.0;
    triParams.densityPercent = 100;

    stepTimer.restart();
    TriangulationResult triResult = triangulatePointCloudMap(
        calib, phase.phaV, phase.phaH, phase.modulation,
        projX, projY, triParams, progress);
    tTriang = stepTimer.elapsed();

    if (!triResult.ok) {
        result.error = triResult.error;
        return result;
    }

    stepTimer.restart();
    logDiagnostics(triResult.diagnostics, calib, phase.phaV, phase.phaH, freq);
    tDiag = stepTimer.elapsed();

    result.pointCloudMap = triResult.pointCloudMap;
    result.sampledPoints = std::move(triResult.sampledPoints);
    result.ok = true;

    if constexpr (kPerfDiag) {
        qDebug() << "[性能] reconstructDense总耗时:" << totalTimer.elapsed() << "ms"
                 << "读图:" << tLoad << "ms"
                 << "相位计算:" << tPhase << "ms"
                 << "投影坐标:" << tProjCoord << "ms"
                 << "三角化:" << tTriang << "ms"
                 << "诊断:" << tDiag << "ms"
                 << "valid:" << triResult.diagnostics.valid;
    }

    qDebug() << "[标定板重建] 稠密重建完成, 有效点:" << triResult.diagnostics.valid;

    return result;
}
