#include "projector_cal.h"
#include "boardConfig.h"
#include "reprojectchartwindow.h"
#include "uiHelpers.h"
#include <QDebug>
#include <QDir>
#include <QFileInfo>
#include <QMessageBox>
#include <QProgressDialog>
#include <QCoreApplication>
#include <cmath>
#include <string>
#include <algorithm>
#include <memory>
#include <QElapsedTimer>
#include <future>

namespace {

constexpr bool kPerfDiag = false;
constexpr bool kProjectorCalDiag = false;
QString findBmp(const QString &folder, int index)
{
    QString padded = QString("%1/%2.bmp").arg(folder).arg(index, 2, 10, QChar('0'));
    if (QFileInfo::exists(padded)) return padded;
    QString unpadded = QString("%1/%2.bmp").arg(folder).arg(index);
    if (QFileInfo::exists(unpadded)) return unpadded;
    return padded;
}

} // anonymous namespace

projector_cal::projector_cal(QObject *parent) {}

cv::Mat PhaseUnwrap::rasterDiagramPhase(const std::vector<cv::Mat>& images,
                                       const std::vector<int>& frequencies) {
    int height = images[0].rows;
    int width = images[0].cols;
    int N = images.size();

    cv::Mat sin_sum = cv::Mat::zeros(height, width, CV_32F);
    cv::Mat cos_sum = cv::Mat::zeros(height, width, CV_32F);

    for (int k = 0; k < N; ++k) {
        cv::Mat gray;
        images[k].convertTo(gray, CV_32F);

        float phase_shift = 2.0f * (float)CV_PI * k / N;

        // 向量化累加：整幅图像乘以 sin/cos 后累加
        sin_sum += gray * std::sin(phase_shift);
        cos_sum += gray * std::cos(phase_shift);
    }

    cv::Mat phase;
    cv::phase(cos_sum, sin_sum, phase);  // phase = atan2(sin_sum, cos_sum)
    phase = -phase;                      // phi = -atan2(sin_sum, cos_sum)，范围 (-2π, 0]
    phase += 2.0f * (float)CV_PI;        // 平移到 [0, 2π)，与 MATLAB LsqPhase 保持一致

    return phase;
}

PhaseUnwrap::PhaseAndMod PhaseUnwrap::rasterDiagramPhaseWithMod(const std::vector<cv::Mat>& images) {
    int height = images[0].rows;
    int width = images[0].cols;
    int N = (int)images.size();

    cv::Mat sin_sum = cv::Mat::zeros(height, width, CV_32F);
    cv::Mat cos_sum = cv::Mat::zeros(height, width, CV_32F);

    for (int k = 0; k < N; ++k) {
        cv::Mat gray;
        images[k].convertTo(gray, CV_32F);
        float phase_shift = 2.0f * (float)CV_PI * k / N;
        sin_sum += gray * std::sin(phase_shift);
        cos_sum += gray * std::cos(phase_shift);
    }

    PhaseAndMod result;
    cv::phase(cos_sum, sin_sum, result.phase);
    result.phase = -result.phase;
    result.phase += 2.0f * (float)CV_PI;

    cv::Mat mag;
    cv::magnitude(sin_sum, cos_sum, mag);
    result.modulation = mag * (2.0f / N);
    return result;
}


namespace {

struct ProjectorPoseResult {
    bool ok = false;
    int index = -1;
    std::vector<cv::Point2f> prjPoints;
    int modFilteredCount = 0;
    qint64 readMs = 0;
    qint64 phaseMs = 0;
    qint64 heteroMs = 0;
    qint64 modMs = 0;
    qint64 interpMs = 0;
};

ProjectorPoseResult processProjectorPose(
    int calibIdx,
    const QString& dataFolder,
    const std::vector<cv::Point2f>& camPoints,
    int totalPoints,
    float modThreshold,
    const std::vector<int>& frequencies,
    double projW,
    double projH)
{
    ProjectorPoseResult result;
    result.index = calibIdx;
    result.prjPoints.resize(totalPoints, cv::Point2f(-1e10f, -1e10f));

    QDir dir(dataFolder);
    if (!dir.exists()) {
        qDebug() << QString("[警告] 文件夹不存在，跳过: %1").arg(dataFolder);
        return result;
    }

    QStringList files_V70, files_V64, files_V59;
    QStringList files_H70, files_H64, files_H59;
    for (int i = 0; i < 4; ++i)   files_V70 << findBmp(dataFolder, i);
    for (int i = 4; i < 8; ++i)   files_V64 << findBmp(dataFolder, i);
    for (int i = 8; i < 12; ++i)  files_V59 << findBmp(dataFolder, i);
    for (int i = 12; i < 16; ++i) files_H70 << findBmp(dataFolder, i);
    for (int i = 16; i < 20; ++i) files_H64 << findBmp(dataFolder, i);
    for (int i = 20; i < 24; ++i) files_H59 << findBmp(dataFolder, i);

    bool v70Exists = QFile::exists(files_V70.first());
    bool h70Exists = QFile::exists(files_H70.first());
    if (!v70Exists || !h70Exists) {
        qDebug() << "[错误] 图像文件缺失!";
        qDebug() << QString("解相失败，跳过位姿 %1").arg(calibIdx + 1);
        return result;
    }

    auto loadImages = [](const QStringList& files) {
        std::vector<cv::Mat> images;
        for (const QString& f : files) {
            cv::Mat img = cv::imread(f.toStdString(), cv::IMREAD_GRAYSCALE);
            if (!img.empty()) images.push_back(img);
        }
        return images;
    };

    QElapsedTimer t;
    t.start();
    auto imagesV70 = loadImages(files_V70);
    auto imagesV64 = loadImages(files_V64);
    auto imagesV59 = loadImages(files_V59);
    auto imagesH70 = loadImages(files_H70);
    auto imagesH64 = loadImages(files_H64);
    auto imagesH59 = loadImages(files_H59);
    result.readMs = t.elapsed();

    if (imagesV70.empty() || imagesV64.empty() || imagesV59.empty() ||
        imagesH70.empty() || imagesH64.empty() || imagesH59.empty()) {
        qDebug() << "[错误] 图像加载不完整，解相失败";
        return result;
    }

    t.restart();
    auto pmV70 = PhaseUnwrap::rasterDiagramPhaseWithMod(imagesV70);
    auto pmV64 = PhaseUnwrap::rasterDiagramPhaseWithMod(imagesV64);
    auto pmV59 = PhaseUnwrap::rasterDiagramPhaseWithMod(imagesV59);
    auto pmH70 = PhaseUnwrap::rasterDiagramPhaseWithMod(imagesH70);
    auto pmH64 = PhaseUnwrap::rasterDiagramPhaseWithMod(imagesH64);
    auto pmH59 = PhaseUnwrap::rasterDiagramPhaseWithMod(imagesH59);
    result.phaseMs = t.elapsed();

    cv::Mat phaV70 = std::move(pmV70.phase);
    cv::Mat phaV64 = std::move(pmV64.phase);
    cv::Mat phaV59 = std::move(pmV59.phase);
    cv::Mat phaH70 = std::move(pmH70.phase);
    cv::Mat phaH64 = std::move(pmH64.phase);
    cv::Mat phaH59 = std::move(pmH59.phase);

    t.restart();
    std::vector<cv::Mat> phaseVAll = {phaV70, phaV64, phaV59};
    std::vector<cv::Mat> phaseHAll = {phaH70, phaH64, phaH59};
    cv::Mat phaV_combined, phaH_combined;
    PhaseUnwrap::heterodynePhase(phaseVAll, frequencies, phaV_combined);
    PhaseUnwrap::heterodynePhase(phaseHAll, frequencies, phaH_combined);
    result.heteroMs = t.elapsed();

    t.restart();
    cv::Mat modV = (pmV70.modulation + pmV64.modulation + pmV59.modulation) / 3.0f;
    cv::Mat modH = (pmH70.modulation + pmH64.modulation + pmH59.modulation) / 3.0f;
    cv::Mat modCombined;
    cv::add(modV, modH, modCombined);
    result.modMs = t.elapsed();

    t.restart();
    int modFilteredCount = 0;
    const double twoPiF = 2.0 * CV_PI * frequencies[0];
    const int rows = phaV_combined.rows;
    const int cols = phaV_combined.cols;

    for (int i = 0; i < totalPoints; ++i) {
        cv::Point2f xy = camPoints[i];
        double x = xy.x, y = xy.y;

        int xf = std::clamp((int)x, 0, modCombined.cols - 1);
        int yf = std::clamp((int)y, 0, modCombined.rows - 1);
        float mod = modCombined.at<float>(yf, xf);

        if (mod < modThreshold) {
            result.prjPoints[i] = cv::Point2f(-1e10f, -1e10f);
            modFilteredCount++;
            continue;
        }

        double pha_x;
        {
            double fy = std::clamp(y, 0.0, (double)(rows - 1));
            double fx = std::clamp(x, 0.0, (double)(cols - 1));
            int y0 = (int)fy, y1 = std::min(y0 + 1, rows - 1);
            int x0 = (int)fx, x1 = std::min(x0 + 1, cols - 1);
            double dy = fy - y0, dx = fx - x0;
            float v00 = phaV_combined.at<float>(y0, x0);
            float v10 = phaV_combined.at<float>(y0, x1);
            float v01 = phaV_combined.at<float>(y1, x0);
            float v11 = phaV_combined.at<float>(y1, x1);
            pha_x = (1-dy)*((1-dx)*v00 + dx*v10) + dy*((1-dx)*v01 + dx*v11);
        }

        double pha_y;
        {
            double fy = std::clamp(y, 0.0, (double)(rows - 1));
            double fx = std::clamp(x, 0.0, (double)(cols - 1));
            int y0 = (int)fy, y1 = std::min(y0 + 1, rows - 1);
            int x0 = (int)fx, x1 = std::min(x0 + 1, cols - 1);
            double dy = fy - y0, dx = fx - x0;
            float v00 = phaH_combined.at<float>(y0, x0);
            float v10 = phaH_combined.at<float>(y0, x1);
            float v01 = phaH_combined.at<float>(y1, x0);
            float v11 = phaH_combined.at<float>(y1, x1);
            pha_y = (1-dy)*((1-dx)*v00 + dx*v10) + dy*((1-dx)*v01 + dx*v11);
        }

        double projX = pha_x * projW / twoPiF;
        double projY = pha_y * projH / twoPiF;

        if (std::isnan(projX) || std::isinf(projX) ||
            std::isnan(projY) || std::isinf(projY)) {
            projX = -1e10;
            projY = -1e10;
        }
        result.prjPoints[i] = cv::Point2f(projX, projY);
    }
    result.interpMs = t.elapsed();
    result.modFilteredCount = modFilteredCount;
    result.ok = true;
    return result;
}

} // anonymous namespace

cv::Mat PhaseUnwrap::computeModulation(const std::vector<cv::Mat>& images,
                                         const std::vector<int>& frequencies) {
    int height = images[0].rows;
    int width = images[0].cols;
    int N_step = images.size() / frequencies.size();
    int numFreqs = frequencies.size();

    cv::Mat modulation = cv::Mat::zeros(height, width, CV_32F);

    for (int f = 0; f < numFreqs; ++f) {
        cv::Mat sin_sum = cv::Mat::zeros(height, width, CV_32F);
        cv::Mat cos_sum = cv::Mat::zeros(height, width, CV_32F);

        for (int k = 0; k < N_step; ++k) {
            cv::Mat gray;
            images[f * N_step + k].convertTo(gray, CV_32F);

            float phase_shift = 2.0f * (float)CV_PI * k / N_step;

            // 向量化累加
            sin_sum += gray * std::sin(phase_shift);
            cos_sum += gray * std::cos(phase_shift);
        }

        // 向量化计算调制量: B = 2 * sqrt(sin^2 + cos^2) / N_step
        cv::Mat mag;
        cv::magnitude(sin_sum, cos_sum, mag);
        modulation += mag * (2.0f / N_step);
    }

    modulation /= numFreqs;
    return modulation;
}

void PhaseUnwrap::heterodynePhase(const std::vector<cv::Mat>& phaseImages,
                                const std::vector<int>& frequencies,
                                cv::Mat& unwrappedPhase) {
    float freq12 = static_cast<float>(frequencies[0] - frequencies[1]);
    float freq23 = static_cast<float>(frequencies[1] - frequencies[2]);
    float freq123 = freq12 - freq23;
    // H4: 频率退化除零守卫 — 频率差为0时无法外差解包裹，返回空矩阵
    if (std::abs(freq123) < 1e-6f || std::abs(freq12) < 1e-6f) {
        unwrappedPhase = cv::Mat();
        return;
    }

    const cv::Mat& PH1 = phaseImages[0];
    const cv::Mat& PH2 = phaseImages[1];
    const cv::Mat& PH3 = phaseImages[2];

    // PH12: if PH1 > PH2 then PH1-PH2 else PH1+2π-PH2
    cv::Mat PH12;
    cv::subtract(PH1, PH2, PH12);
    cv::add(PH12, cv::Scalar(2.0f * (float)CV_PI), PH12, (PH1 <= PH2));

    // PH23: if PH2 > PH3 then PH2-PH3 else PH2+2π-PH3
    cv::Mat PH23;
    cv::subtract(PH2, PH3, PH23);
    cv::add(PH23, cv::Scalar(2.0f * (float)CV_PI), PH23, (PH2 <= PH3));

    // PH123: if PH12 > PH23 then PH12-PH23 else PH12+2π-PH23
    cv::Mat PH123;
    cv::subtract(PH12, PH23, PH123);
    cv::add(PH123, cv::Scalar(2.0f * (float)CV_PI), PH123, (PH12 <= PH23));

    // 向量化 floor：截断 + 负数修正，利用 SIMD 加速
    // 截断 toward zero 对负数多1，需检测 src < truncated 并减1修正
    auto matFloor = [](const cv::Mat& src) -> cv::Mat {
        cv::Mat dst;
        src.convertTo(dst, CV_32S);
        dst.convertTo(dst, CV_32F);
        cv::Mat correction = (src < dst);
        correction.convertTo(correction, CV_32F, 1.0 / 255.0);
        dst -= correction;
        return dst;
    };

    // ph23UnWrap
    float R23 = freq23 / freq123;
    cv::Mat Nwrap23 = matFloor((PH123 * R23 - PH23) / (2.0f * (float)CV_PI) + 0.5f);
    cv::Mat ph23UnWrap = Nwrap23 * (2.0f * (float)CV_PI) + PH23;

    // ph12UnWrap
    float R12 = freq12 / freq123;
    cv::Mat Nwrap12 = matFloor((PH123 * R12 - PH12) / (2.0f * (float)CV_PI) + 0.5f);
    cv::Mat ph12UnWrap = Nwrap12 * (2.0f * (float)CV_PI) + PH12;

    // ph1UnWrap
    float R1 = static_cast<float>(frequencies[0]) / freq12;
    cv::Mat Nwrap1 = matFloor((ph12UnWrap * R1 - PH1) / (2.0f * (float)CV_PI) + 0.5f);
    unwrappedPhase = Nwrap1 * (2.0f * (float)CV_PI) + PH1;
}

void PhaseUnwrap::unwrapPhase(cv::Mat& phase) {
    int height = phase.rows;
    int width = phase.cols;

    for (int y = 0; y < height; ++y) {
        float* row = phase.ptr<float>(y);
        for (int x = 1; x < width; ++x) {
            float diff = row[x] - row[x - 1];

            if (diff > CV_PI) {
                for (int k = x; k < width; ++k) row[k] -= 2 * CV_PI;
            } else if (diff < -CV_PI) {
                for (int k = x; k < width; ++k) row[k] += 2 * CV_PI;
            }
        }
    }

    for (int x = 0; x < width; ++x) {
        for (int y = 1; y < height; ++y) {
            float diff = phase.at<float>(y, x) - phase.at<float>(y - 1, x);

            if (diff > CV_PI) {
                for (int k = y; k < height; ++k) phase.at<float>(k, x) -= 2 * CV_PI;
            } else if (diff < -CV_PI) {
                for (int k = y; k < height; ++k) phase.at<float>(k, x) += 2 * CV_PI;
            }
        }
    }
}

int projector_cal::start(const QString &calibFolder,
                         const BoardConfig &config,
                         const std::vector<std::vector<cv::Point2f>> &cameraImagePoints,
                         const QStringList &successSubDirs,
                         QWidget *parentWidget,
                         QProgressDialog *externalProgress)
{
    //emit logMessage("=== 开始投影仪标定解相 (多频外差法) ===");

    int W = config.projectorWidth;
    int H = config.projectorHeight;
    int points_per_row = config.cols;
    int points_per_col = config.rows;
    int total_points = points_per_row * points_per_col;
    std::vector<int> frequencies = {70, 64, 59};

    int calib_num = cameraImagePoints.size();
    if (calib_num == 0) {
        emit logMessage("错误：未传入相机角点数据！");
        return -1;
    }

    qDebug() << "=== 投影仪标定解相 (多频外差法) ===";
    qDebug() << "标定组数:" << calib_num << "条纹频率:" << frequencies[0] << "/" << frequencies[1] << "/" << frequencies[2];

    // 构建实际文件夹路径列表：优先使用 successSubDirs，回退到索引
    QStringList dataFolders;
    if (!successSubDirs.isEmpty() && successSubDirs.size() == calib_num) {
        for (const QString& subName : successSubDirs) {
            dataFolders.append(calibFolder + "/" + subName);
        }
        qDebug() << "使用相机标定记录的文件夹名（" << calib_num << "组）";
    } else {
        emit logMessage(QString("[警告] 未收到成功文件夹列表，回退使用索引1~%1").arg(calib_num));
        for (int i = 0; i < calib_num; ++i) {
            dataFolders.append(QString("%1/%2").arg(calibFolder).arg(i + 1));
        }
    }

    int validFolderCount = 0;
    for (const QString& folder : dataFolders) {
        if (QDir(folder).exists()) validFolderCount++;
    }

    if (validFolderCount == 0) {
        emit logMessage("错误：没有找到任何标定文件夹！");
        return -1;
    }

    if (validFolderCount < calib_num) {
        emit logMessage(QString("[警告] 标定数据不完整！需要%1个文件夹，实际只找到%2个。").arg(calib_num).arg(validFolderCount));
    }

    qDebug() << "找到" << validFolderCount << "组有效文件夹，开始逐组解相...";

    QProgressDialog *progress = externalProgress;
    std::unique_ptr<QProgressDialog> ownProgress;
    if (!progress) {
        ownProgress = std::make_unique<QProgressDialog>(parentWidget);
        ownProgress->setWindowTitle(QString::fromUtf8("投影仪标定"));
        ownProgress->setModal(true);
        ownProgress->setMinimumDuration(0);
        ownProgress->setCancelButton(nullptr);
        ownProgress->setRange(0, 100);
        ownProgress->setValue(0);
        UiHelpers::fixProgressDialogPalette(*ownProgress);
        progress = ownProgress.get();
    }
    progress->setLabelText(QString::fromUtf8("正在逐组解析相位与亚像素插值..."));
    progress->setRange(0, 100);
    progress->setValue(20);
    QCoreApplication::processEvents();

    std::vector<std::vector<cv::Point2f>> prjPoints(calib_num, std::vector<cv::Point2f>(total_points));

    QElapsedTimer totalTimer;
    totalTimer.start();
    qint64 tReadTotal = 0, tPhaseTotal = 0, tHeteroTotal = 0, tModTotal = 0, tInterpTotal = 0;

    const int maxConcurrency = std::max(1, (int)std::thread::hardware_concurrency() - 1);
    const double projW = config.projectorWidth;
    const double projH = config.projectorHeight;
    const float modThreshold = 15.0f;

    std::vector<ProjectorPoseResult> allResults(calib_num);

    for (int start = 0; start < calib_num; start += maxConcurrency) {
        int batchEnd = std::min(start + maxConcurrency, calib_num);

        std::vector<std::future<ProjectorPoseResult>> futures;
        for (int i = start; i < batchEnd; ++i) {
            futures.push_back(std::async(std::launch::async, processProjectorPose,
                i, dataFolders[i], cameraImagePoints[i], total_points, modThreshold,
                std::cref(frequencies), projW, projH));
        }

        for (size_t fi = 0; fi < futures.size(); ++fi) {
            ProjectorPoseResult r = futures[fi].get();
            int idx = r.index;
            allResults[idx] = std::move(r);
            int pct = 20 + ((idx + 1) * 55) / calib_num;
            progress->setValue(pct);
            progress->setLabelText(QString::fromUtf8("正在解析第 %1/%2 组相位...").arg(idx + 1).arg(calib_num));
            QCoreApplication::processEvents();
            if (progress->wasCanceled()) return -1;
        }
    }

    for (int i = 0; i < calib_num; ++i) {
        ProjectorPoseResult& r = allResults[i];
        if (!r.ok) continue;

        prjPoints[i] = std::move(r.prjPoints);
        if constexpr (kProjectorCalDiag) {
            if (r.modFilteredCount > 0) {
                qDebug() << QString("[诊断] 位姿%1 调制过滤: %2/%3点低于阈值%4")
                    .arg(i + 1).arg(r.modFilteredCount).arg(total_points).arg(modThreshold);
            }
        }

        tReadTotal += r.readMs;
        tPhaseTotal += r.phaseMs;
        tHeteroTotal += r.heteroMs;
        tModTotal += r.modMs;
        tInterpTotal += r.interpMs;
    }
    if constexpr (kPerfDiag) {
    qDebug() << "[性能] 逐位姿解相总耗时:" << totalTimer.elapsed() << "ms"
             << "读取:" << tReadTotal << "ms"
             << "包裹相位:" << tPhaseTotal << "ms"
             << "外差解包:" << tHeteroTotal << "ms"
             << "调制计算:" << tModTotal << "ms"
             << "亚像素插值:" << tInterpTotal << "ms";
    }

    QElapsedTimer solveTimer;
    solveTimer.start();
    progress->setValue(75);
    progress->setLabelText(QString::fromUtf8("正在执行投影仪标定求解..."));
    QCoreApplication::processEvents();

    QString camCalibPath = calibFolder + "/camera_calib.xml";
    cv::FileStorage camFs(camCalibPath.toStdString(), cv::FileStorage::READ);
    std::string boardTypeStr = "symmetric";
    int boardRows = config.rows, boardCols = config.cols;
    double squareSize = config.squareSize;
    if (camFs.isOpened()) {
        cv::FileNode boardTypeNode = camFs["boardType"];
        if (!boardTypeNode.empty()) {
            boardTypeStr = (std::string)boardTypeNode;
        }
        camFs["boardRows"] >> boardRows;
        camFs["boardCols"] >> boardCols;
        camFs["boardSquareSize"] >> squareSize;
        camFs.release();
    }

    bool isAsymmetric = (boardTypeStr == "asymmetric");
    /*emit logMessage(QString("读取标定板类型: %1 (%2x%3, 间距%4mm)")
        .arg(QString::fromStdString(boardTypeStr)).arg(boardRows).arg(boardCols).arg(squareSize));*/

    std::vector<std::vector<cv::Point3f>> objectPointsAll;
    for (int i = 0; i < calib_num; ++i) {
        std::vector<cv::Point3f> objpts;
        for (int r = 0; r < boardRows; ++r) {
            for (int c = 0; c < boardCols; ++c) {
                float x = isAsymmetric ? (2.0f * c + r % 2) * squareSize : c * squareSize;
                float y = r * squareSize;
                objpts.emplace_back(x, y, 0.0f);
            }
        }
        objectPointsAll.push_back(objpts);
    }

    // 数据清洗：过滤掉包含无效标记点(-1e10)或NaN/Inf的姿态
    std::vector<std::vector<cv::Point3f>> clean_objPoints;
    std::vector<std::vector<cv::Point2f>> clean_prjPoints;
    QStringList cleanSubDirs;
    for (int i = 0; i < calib_num; ++i) {
        bool isGood = true;
        if ((int)prjPoints[i].size() != total_points) { isGood = false; }
        if (isGood) {
            for (const auto& pt : prjPoints[i]) {
                if (std::isnan(pt.x) || std::isnan(pt.y) || std::isinf(pt.x) || std::isinf(pt.y)) { isGood = false; break; }
                if (pt.x <= -1e9 || pt.y <= -1e9) { isGood = false; break; }
            }
        }
        if (isGood) {
            clean_objPoints.push_back(objectPointsAll[i]);
            clean_prjPoints.push_back(prjPoints[i]);
            cleanSubDirs.append(i < successSubDirs.size() ? successSubDirs[i] : QString::number(i + 1));
        }
    }

    if (clean_prjPoints.empty()) {
        emit logMessage("错误：所有标定姿态的投影仪角点均无效，无法执行投影仪标定");
        return -1;
    }
    if ((int)clean_prjPoints.size() < calib_num) {
        emit logMessage(QString("[警告] 投影仪标定：过滤掉 %1 个无效姿态，剩余 %2 个有效姿态")
            .arg(calib_num - (int)clean_prjPoints.size()).arg((int)clean_prjPoints.size()));
    }

    cv::Mat Kp, distP;
    std::vector<cv::Mat> rvecsP, tvecsP;
    cv::Size prjSize(config.projectorWidth, config.projectorHeight);

    qDebug() << "[诊断] calibrateCamera #1 (投影仪标定) 输入:" << clean_objPoints.size() << "组姿态, prjSize=" << prjSize.width << "x" << prjSize.height;
    double rmsP;
    try {
        rmsP = cv::calibrateCamera(clean_objPoints, clean_prjPoints, prjSize,
                                    Kp, distP, rvecsP, tvecsP);
    } catch (const cv::Exception& e) {
        qDebug() << "[崩溃] calibrateCamera #1 抛出异常:" << e.what() << " code=" << e.code << " file=" << e.file << " line=" << e.line;
        throw;
    }
    if constexpr (kPerfDiag) {
    qDebug() << "[性能] 投影仪calibrateCamera耗时:" << solveTimer.elapsed() << "ms RMS=" << rmsP;
    }

    if constexpr (kProjectorCalDiag) {
        auto homographySummary = [&](const std::vector<std::vector<cv::Point2f>>& pts) -> QString {
            QList<QPair<int, double>> ranked;
            double sumRms = 0.0;
            int validPoseCount = 0;

            for (int ci = 0; ci < calib_num; ++ci) {
                std::vector<cv::Point2f> src;
                std::vector<cv::Point2f> dst;
                for (int pi = 0; pi < total_points; ++pi) {
                    const cv::Point2f& p = pts[ci][pi];
                    if (p.x <= -1e9 || p.y <= -1e9 || !std::isfinite(p.x) || !std::isfinite(p.y)) continue;
                    const cv::Point3f& obj = objectPointsAll[ci][pi];
                    src.emplace_back(obj.x, obj.y);
                    dst.push_back(p);
                }

                if (src.size() < 4) {
                    ranked.append({ci + 1, std::numeric_limits<double>::infinity()});
                    continue;
                }

                cv::Mat Hmat = cv::findHomography(src, dst, 0);
                if (Hmat.empty()) {
                    ranked.append({ci + 1, std::numeric_limits<double>::infinity()});
                    continue;
                }

                std::vector<cv::Point2f> projected;
                cv::perspectiveTransform(src, projected, Hmat);

                double err2 = 0.0;
                for (size_t pi = 0; pi < dst.size(); ++pi) {
                    cv::Point2f d = projected[pi] - dst[pi];
                    err2 += d.x * d.x + d.y * d.y;
                }
                double rms = std::sqrt(err2 / static_cast<double>(dst.size()));
                ranked.append({ci + 1, rms});
                sumRms += rms;
                validPoseCount++;
            }

            std::sort(ranked.begin(), ranked.end(),
                [](const auto& a, const auto& b) { return a.second > b.second; });

            QStringList worstList;
            int showN = std::min(5, static_cast<int>(ranked.size()));
            for (int i = 0; i < showN; ++i) {
                if (std::isfinite(ranked[i].second)) {
                    worstList.append(QString("位姿%1=%2").arg(ranked[i].first).arg(ranked[i].second, 0, 'f', 2));
                } else {
                    worstList.append(QString("位姿%1=无效").arg(ranked[i].first));
                }
            }

            double avgRms = validPoseCount > 0 ? sumRms / validPoseCount : 0.0;
            double maxRms = (!ranked.empty() && std::isfinite(ranked.first().second)) ? ranked.first().second : 0.0;
            return QString("平均=%1 最大=%2 最差5个: %3")
                .arg(avgRms, 0, 'f', 2)
                .arg(maxRms, 0, 'f', 2)
                .arg(worstList.join(", "));
        };

        qDebug() << "[诊断] bilinear RMS=" << rmsP;
        qDebug() << "[诊断] 单姿态 Homography RMS:";
        qDebug() << "[诊断] bilinear     " << homographySummary(prjPoints);

        auto dumpWorstPointResiduals = [&](const std::vector<std::vector<cv::Point2f>>& pts, const QString& tag) {
            std::vector<double> sumErr(total_points, 0.0);
            std::vector<int> cnt(total_points, 0);

            for (int ci = 0; ci < calib_num; ++ci) {
                std::vector<cv::Point2f> src;
                std::vector<cv::Point2f> dst;
                std::vector<int> idx;
                for (int pi = 0; pi < total_points; ++pi) {
                    const cv::Point2f& p = pts[ci][pi];
                    if (p.x <= -1e9 || p.y <= -1e9 || !std::isfinite(p.x) || !std::isfinite(p.y)) continue;
                    const cv::Point3f& obj = objectPointsAll[ci][pi];
                    src.emplace_back(obj.x, obj.y);
                    dst.push_back(p);
                    idx.push_back(pi);
                }

                if (src.size() < 4) continue;

                cv::Mat Hmat = cv::findHomography(src, dst, 0);
                if (Hmat.empty()) continue;

                std::vector<cv::Point2f> projected;
                cv::perspectiveTransform(src, projected, Hmat);
                for (size_t k = 0; k < projected.size(); ++k) {
                    cv::Point2f d = projected[k] - dst[k];
                    double err = std::sqrt(d.x * d.x + d.y * d.y);
                    int pi = idx[k];
                    sumErr[pi] += err;
                    cnt[pi] += 1;
                }
            }

            struct Item { int idx; double err; };
            std::vector<Item> ranked;
            ranked.reserve(total_points);
            for (int pi = 0; pi < total_points; ++pi) {
                if (cnt[pi] == 0) continue;
                ranked.push_back({pi, sumErr[pi] / cnt[pi]});
            }
            std::sort(ranked.begin(), ranked.end(), [](const Item& a, const Item& b) { return a.err > b.err; });

            QStringList worstList;
            int showN = std::min(10, static_cast<int>(ranked.size()));
            int cols = points_per_row;
            for (int i = 0; i < showN; ++i) {
                int pi = ranked[i].idx;
                int row = pi / cols;
                int col = pi % cols;
                worstList.append(QString("%1(r%2,c%3)=%4").arg(pi).arg(row).arg(col).arg(ranked[i].err, 0, 'f', 2));
            }

            qDebug() << QString("[诊断] %1 单姿态Homography最差点(按平均残差): %2")
                .arg(tag).arg(worstList.join(", "));
        };

        dumpWorstPointResiduals(prjPoints, "bilinear");
    } // kProjectorCalDiag

    if constexpr (kPerfDiag) {
    qDebug() << "[性能] 诊断+标定求解总耗时:" << solveTimer.elapsed() << "ms";
    }

    progress->setValue(85);
    progress->setLabelText(QString::fromUtf8("正在保存投影仪标定结果..."));
    QCoreApplication::processEvents();

    qDebug() << "投影仪标定完成，重投影误差:" << rmsP;

    QList<double> perImageErrors;
    for (size_t i = 0; i < clean_objPoints.size(); ++i) {
        std::vector<cv::Point2f> projectedPoints;
        cv::projectPoints(clean_objPoints[i], rvecsP[i], tvecsP[i],
                          Kp, distP, projectedPoints);
        double totalError = 0;
        for (size_t j = 0; j < clean_prjPoints[i].size(); ++j) {
            totalError += cv::norm(clean_prjPoints[i][j] - projectedPoints[j]);
        }
        perImageErrors.append(totalError / clean_prjPoints[i].size());
    }

    {
        QList<QPair<int, double>> ranked;
        for (int i = 0; i < perImageErrors.size(); ++i)
            ranked.append({i + 1, perImageErrors[i]});
        std::sort(ranked.begin(), ranked.end(),
            [](const auto& a, const auto& b) { return a.second > b.second; });
        int showN = std::min(5, static_cast<int>(ranked.size()));
        QStringList worstList;
        for (int i = 0; i < showN; ++i)
            worstList.append(QString("位姿%1=%2").arg(ranked[i].first).arg(ranked[i].second, 0, 'f', 2));
        double avgError = 0;
        for (double e : perImageErrors) avgError += e;
        avgError /= perImageErrors.size();
        qDebug() << "[诊断] 投影仪每姿态误差: 平均=" << avgError << "最大=" << ranked[0].second
                     << " 最差5个:" << worstList.join(", ");
    }

    QString savePath = calibFolder + "/projector_imagePoints.xml";
    cv::FileStorage fs(savePath.toStdString(), cv::FileStorage::WRITE);
    if (fs.isOpened()) {
        fs << "prjPoints" << "[";
        for (const auto& pts : clean_prjPoints) fs << pts;
        fs << "]";
        fs << "prjRms" << rmsP;
        fs << "perImageReprojectErrors" << "[";
        for (double e : perImageErrors) fs << e;
        fs << "]";
        fs.release();
        emit logMessage("投影仪角点坐标已保存至: " + savePath);
    } else {
        emit logMessage("文件保存失败：" + savePath);
    }

    // ========== 系统联合标定 ==========
    qDebug() << "=== 开始系统联合标定 ===";
    progress->setValue(88);
    progress->setLabelText(QString::fromUtf8("正在执行系统联合标定..."));
    QCoreApplication::processEvents();

    QString camCalibPath2 = calibFolder + "/camera_calib.xml";
    cv::FileStorage camFs2(camCalibPath2.toStdString(), cv::FileStorage::READ);
    if (!camFs2.isOpened()) {
        emit logMessage("错误：无法读取相机标定文件，跳过系统联合标定");
        emit calibComplete(rmsP, perImageErrors, successSubDirs);
        return 0;
    }

    cv::Mat Kc, distC;
    camFs2["cameraMatrix"] >> Kc;
    camFs2["distCoeffs"] >> distC;
    cv::Vec2i imgSzVec;
    camFs2["imageSize"] >> imgSzVec;
    cv::Size camSize(imgSzVec[0], imgSzVec[1]);

    std::string mergedBoardType = boardTypeStr;
    camFs2.release();

    if (Kc.empty() || camSize.width <= 0 || camSize.height <= 0) {
        emit logMessage("错误：相机标定数据不完整，跳过系统联合标定");
        emit calibComplete(rmsP, perImageErrors, successSubDirs);
        return 0;
    }

    bool isAsymSys = (mergedBoardType == "asymmetric");

    std::vector<cv::Point3f> objp;
    for (int r = 0; r < boardRows; ++r) {
        for (int c = 0; c < boardCols; ++c) {
            float x = isAsymSys ? (2.0f * c + r % 2) * squareSize : c * squareSize;
            float y = r * squareSize;
            objp.emplace_back(x, y, 0.0f);
        }
    }

    // 数据清洗
    std::vector<std::vector<cv::Point3f>> valid_objPoints;
    std::vector<std::vector<cv::Point2f>> valid_camPoints;
    std::vector<std::vector<cv::Point2f>> valid_prjPoints;
    int tppv = boardRows * boardCols;

    for (size_t i = 0; i < cameraImagePoints.size(); ++i) {
        bool isGood = true;
        if ((int)cameraImagePoints[i].size() != tppv || (int)prjPoints[i].size() != tppv)
            isGood = false;
        for (const auto& pt : cameraImagePoints[i])
            if (std::isnan(pt.x) || std::isnan(pt.y)) isGood = false;
        int zeroCount = 0;
        for (const auto& pt : prjPoints[i]) {
            if (std::isnan(pt.x) || std::isnan(pt.y) || std::isinf(pt.x) || std::isinf(pt.y))
                isGood = false;
            if (pt.x <= -1e9 || pt.y <= -1e9) isGood = false;
            if (pt.x == 0.0 && pt.y == 0.0) zeroCount++;
        }
        if (zeroCount == tppv) isGood = false;
        if (isGood) {
            valid_objPoints.push_back(objp);
            valid_camPoints.push_back(cameraImagePoints[i]);
            valid_prjPoints.push_back(prjPoints[i]);
        }
    }

    if (valid_camPoints.empty()) {
        emit logMessage("错误：所有标定姿态中都包含无效值(NaN)，无法生成系统标定文件");
        emit calibComplete(rmsP, perImageErrors, successSubDirs);
        return 0;
    }

    qDebug() << "数据清洗完毕！总共" << cameraImagePoints.size() << "组姿态，采纳了" << valid_camPoints.size() << "组有效姿态。";

    progress->setLabelText(QString::fromUtf8("正在优化相机与投影仪参数..."));
    QCoreApplication::processEvents();

    cv::Size prjSizeSys(config.projectorWidth, config.projectorHeight);

    std::vector<cv::Mat> rvecsC, tvecsC;
    // 跳过 calibrateCamera #2，直接用已加载的相机参数 Kc/distC
    // 只需计算第一个有效姿态的位姿用于后续 Hc 构造
    cv::Mat Hc, Hp;
    try {
        cv::Mat rvec, tvec;
        const bool pnpOk = cv::solvePnP(valid_objPoints[0], valid_camPoints[0], Kc, distC, rvec, tvec);
        if (!pnpOk || rvec.empty() || tvec.empty()) {
            emit logMessage("错误：solvePnP 求解位姿失败，无法生成系统标定文件");
            emit calibComplete(rmsP, perImageErrors, successSubDirs);
            return 0;
        }
        rvecsC.push_back(rvec);
        tvecsC.push_back(tvec);
    } catch (const cv::Exception& e) {
        emit logMessage(QString("错误：solvePnP 异常: %1").arg(e.what()));
        emit calibComplete(rmsP, perImageErrors, successSubDirs);
        return 0;
    }

    qDebug() << "系统联合标定 - 复用投影仪单独标定结果 Kp/distP/rvecsP/tvecsP";

    QElapsedTimer totalEndCheck;
    totalEndCheck.start();

    cv::Mat Rc_1, Rp_1;
    qDebug() << "[诊断] Rc_1 size:" << Rc_1.rows << "x" << Rc_1.cols << " rvecsC[0] size:" << rvecsC[0].rows << "x" << rvecsC[0].cols;
    cv::Rodrigues(rvecsC[0], Rc_1);
    cv::Rodrigues(rvecsP[0], Rp_1);
    cv::Mat Rt_c, Rt_p;
    cv::hconcat(Rc_1, tvecsC[0], Rt_c);
    cv::hconcat(Rp_1, tvecsP[0], Rt_p);
    qDebug() << "[诊断] Rt_c size:" << Rt_c.rows << "x" << Rt_c.cols << " Rt_p size:" << Rt_p.rows << "x" << Rt_p.cols;

    Hc = Kc * Rt_c;
    Hp = Kp * Rt_p;

    const double hcDiv = Hc.at<double>(2, 3);
    const double hpDiv = Hp.at<double>(2, 3);
    if (std::abs(hcDiv) < 1e-12 || std::abs(hpDiv) < 1e-12) {
        emit logMessage("错误：Hc/Hp 归一化除零（平移分量Z≈0），无法生成系统标定文件");
        emit calibComplete(rmsP, perImageErrors, successSubDirs);
        return 0;
    }
    Hc = Hc / hcDiv;
    Hp = Hp / hpDiv;

    qDebug() << "单应性矩阵 Hc 和 Hp 已归一化";

    progress->setValue(95);
    progress->setLabelText(QString::fromUtf8("正在保存系统联合标定结果..."));
    QCoreApplication::processEvents();

    QString sysPath = calibFolder + "/system_calib.xml";
    cv::FileStorage fsSys(sysPath.toStdString(), cv::FileStorage::WRITE);
    if (fsSys.isOpened()) {
        fsSys << "Hc" << Hc;
        fsSys << "Hp" << Hp;
        fsSys << "Kc" << Kc;
        fsSys << "distCoeffs" << distC;
        fsSys << "Kp" << Kp;
        fsSys << "prjWidth" << config.projectorWidth;
        fsSys << "prjHeight" << config.projectorHeight;
        fsSys.release();
        qDebug() << "系统联合标定完成！已保存 system_calib.xml";
    } else {
        emit logMessage("错误：系统标定文件保存失败！");
    }

    emit calibComplete(rmsP, perImageErrors, cleanSubDirs);

    if constexpr (kPerfDiag) {
    qDebug() << "[性能] 投影仪标定总耗时:" << totalTimer.elapsed() << "ms"
             << "(含系统联合标定" << totalEndCheck.elapsed() << "ms)"
             << "诊断开关:" << (kProjectorCalDiag ? "ON" : "OFF");
    }

    progress->setValue(100);
    QCoreApplication::processEvents();

    return 0;
}

