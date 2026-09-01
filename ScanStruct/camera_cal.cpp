//相机标定
#include "camera_cal.h"
#include "boardConfig.h"
#include "reprojectchartwindow.h"
#include <QDebug>
#include <QProgressDialog>
#include <QCoreApplication>
#include <QMessageBox>
#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QElapsedTimer>
#include <future>
#include <opencv2/imgproc.hpp>
#include "uiHelpers.h"

namespace {
constexpr bool kPerfDiag = false;
}

camera_cal::camera_cal(QObject *parent)
    : QObject(parent)
{
}

namespace {
struct CameraDetectResult {
    bool found = false;
    int imageIndex = -1;
    std::vector<cv::Point2f> corners;
    cv::Mat imgOriginal;
    cv::Size patternSize;
    int detectedMode = 0;
    QString subDirName;
    QString subDirPath;
    qint64 readMs = 0;
    qint64 preprocessMs = 0;
    qint64 detectMs = 0;
};

CameraDetectResult detectCameraCalibImage(
    const QString& filePath,
    int index,
    const cv::Size& imageSizeRef,
    int detectedMode,
    cv::Size patternSizeSym,
    cv::Size patternSizeAsym,
    cv::Size activePatternSize,
    const cv::SimpleBlobDetector::Params& whiteParams,
    const cv::SimpleBlobDetector::Params& blackParams)
{
    CameraDetectResult result;
    result.imageIndex = index;

    QElapsedTimer t;
    t.start();
    cv::Mat img = cv::imread(filePath.toStdString(), cv::IMREAD_GRAYSCALE);
    result.readMs = t.elapsed();
    if (img.empty()) return result;

    if (imageSizeRef.width > 0 && img.size() != imageSizeRef) return result;

    t.restart();
    cv::Mat processed;
    {
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(2.0, cv::Size(8, 8));
        clahe->apply(img, processed);
        cv::GaussianBlur(processed, processed, cv::Size(3, 3), 0);
    }
    result.preprocessMs = t.elapsed();

    auto whiteDet = cv::SimpleBlobDetector::create(whiteParams);
    auto blackDet = cv::SimpleBlobDetector::create(blackParams);

    auto tryDetect = [](const cv::Mat& src, cv::Size psz, int flags,
                         const cv::Ptr<cv::SimpleBlobDetector>& det,
                         std::vector<cv::Point2f>& out) -> bool {
        try {
            return cv::findCirclesGrid(src, psz, out, flags, det);
        } catch (const cv::Exception&) {
            return false;
        }
    };

    cv::Mat inverted;
    int successFlags = 0;  // 记录检测成功时使用的 flags
    t.restart();

    if (detectedMode == 0) {
        result.found = tryDetect(processed, patternSizeAsym, cv::CALIB_CB_ASYMMETRIC_GRID, whiteDet, result.corners);
        if (result.found) successFlags = cv::CALIB_CB_ASYMMETRIC_GRID;
        if (!result.found) {
            cv::bitwise_not(processed, inverted);
            result.found = tryDetect(inverted, patternSizeAsym, cv::CALIB_CB_ASYMMETRIC_GRID, blackDet, result.corners);
            if (result.found) successFlags = cv::CALIB_CB_ASYMMETRIC_GRID;
            if (!result.found) inverted.release();
        }

        if (!result.found) {
            result.found = tryDetect(processed, patternSizeSym, cv::CALIB_CB_SYMMETRIC_GRID, whiteDet, result.corners);
            if (result.found) successFlags = cv::CALIB_CB_SYMMETRIC_GRID;
        }
        if (!result.found && inverted.empty()) {
            cv::bitwise_not(processed, inverted);
        }
        if (!result.found) {
            result.found = tryDetect(inverted, patternSizeSym, cv::CALIB_CB_SYMMETRIC_GRID, blackDet, result.corners);
            if (result.found) successFlags = cv::CALIB_CB_SYMMETRIC_GRID;
        }

        if (result.found) {
            result.detectedMode = (successFlags == cv::CALIB_CB_ASYMMETRIC_GRID) ? 2 : 1;
            result.patternSize = (result.detectedMode == 2) ? patternSizeAsym : patternSizeSym;
        }
    } else {
        int flags = (detectedMode == 2) ? cv::CALIB_CB_ASYMMETRIC_GRID : cv::CALIB_CB_SYMMETRIC_GRID;
        result.found = tryDetect(processed, activePatternSize, flags, whiteDet, result.corners);
        if (!result.found) {
            cv::bitwise_not(processed, inverted);
            result.found = tryDetect(inverted, activePatternSize, flags, blackDet, result.corners);
        }
        if (result.found) {
            result.detectedMode = detectedMode;
            result.patternSize = activePatternSize;
        }
    }
    result.detectMs = t.elapsed();

    if (result.found) {
        result.imgOriginal = img.clone();
        result.subDirName = QFileInfo(filePath).dir().dirName();
        result.subDirPath = QFileInfo(filePath).dir().absolutePath();
    }

    return result;
}
}


int camera_cal::start(const QString &imageFolder, const BoardConfig &config, QWidget *parentWidget, const QStringList &includeSubDirs)
{
    qDebug() << "=== 开始相机标定 ===";
    qDebug() << "图片文件夹:" << imageFolder;

    QElapsedTimer totalTimer;
    totalTimer.start();
    qint64 tCollectPaths = 0, tReadImages = 0, tPreprocess = 0, tFindCircles = 0, tPreviewGen = 0;

    // 1. 获取所有子文件夹（按名称排序）
    QDir rootDir(imageFolder);
    rootDir.setFilter(QDir::Dirs | QDir::NoDotAndDotDot);
    rootDir.setSorting(QDir::Name);
    QFileInfoList subDirList = rootDir.entryInfoList();
    qDebug() << "找到子文件夹数量:" << subDirList.size();

    if (subDirList.isEmpty()) {
        QMessageBox::warning(parentWidget, "错误", "文件夹中没有子文件夹！");
        return -1;
    }

    // 2. 收集每个子文件夹中对应索引的图片
    QStringList imagePaths;
    const QString targetFileName = QString("%1.bmp").arg(config.imageIndex);
    qDebug() << "目标文件名:" << targetFileName;
    for (const QFileInfo &subDirInfo : subDirList) {
        QString subDirPath = subDirInfo.absoluteFilePath();
        QString filePath = subDirPath + "/" + targetFileName;
        if (QFile::exists(filePath)) {
            imagePaths.append(filePath);
            qDebug() << "找到图片:" << filePath;
        } else {
            qWarning() << "文件不存在:" << filePath;
        }
    }
    qDebug() << "有效图片数量:" << imagePaths.size();

    if (!includeSubDirs.isEmpty()) {
        QStringList filteredPaths;
        for (const QString &path : imagePaths) {
            if (includeSubDirs.contains(QFileInfo(path).dir().dirName())) {
                filteredPaths.append(path);
            }
        }
        imagePaths = filteredPaths;
        qDebug() << "过滤后图片数量:" << imagePaths.size();
    }

    if (imagePaths.isEmpty()) {
        QMessageBox::warning(parentWidget, "错误", QString("未找到任何标定图片（%1）！").arg(targetFileName));
        return -1;
    }

    cv::Size patternSize(config.cols, config.rows);
    float squareSize = static_cast<float>(config.squareSize);

    // 同时准备两种模式的 patternSize
    // 对称板: patternSize(cols, rows), 角点数 = cols * rows
    // 非对称板: patternSize(cols, rows), 奇数行 cols 个, 偶数行 cols-1 个
    cv::Size patternSizeSym(config.cols, config.rows);
    cv::Size patternSizeAsym(config.cols, config.rows);

    std::vector<cv::Point3f> objPointSym;
    for (int i = 0; i < config.rows; ++i)
        for (int j = 0; j < config.cols; ++j)
            objPointSym.emplace_back(j * squareSize, i * squareSize, 0);

    std::vector<cv::Point3f> objPointAsym;
    for (int i = 0; i < config.rows; ++i)
        for (int j = 0; j < config.cols; ++j)
            objPointAsym.emplace_back((2 * j + i % 2) * squareSize, i * squareSize, 0);

    // 实际使用的模式，第一张图检测成功后锁定
    int detectedMode = 0;  // 0=未确定, 1=对称, 2=非对称
    cv::Size activePatternSize;
    std::vector<cv::Point3f> activeObjectPoint;

    // 4. 圆心检测进度对话框
    QProgressDialog progress("正在检测圆心...", "取消", 0, imagePaths.size(), parentWidget);
    progress.setWindowTitle("相机标定 - 圆心检测");
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(0);
    UiHelpers::fixProgressDialogPalette(progress);
    progress.show();

    // 5. Blob 检测器参数 - 白色圆点检测
    cv::SimpleBlobDetector::Params whiteParams;
    whiteParams.filterByColor = false;
    whiteParams.minThreshold = 20;
    whiteParams.maxThreshold = 220;
    whiteParams.thresholdStep = 10;
    whiteParams.filterByArea = true;
    whiteParams.minArea = 30;
    whiteParams.maxArea = 15000;
    whiteParams.minDistBetweenBlobs = 20;
    whiteParams.filterByCircularity = true;
    whiteParams.minCircularity = 0.6f;
    whiteParams.filterByConvexity = true;
    whiteParams.minConvexity = 0.7f;
    whiteParams.filterByInertia = true;
    whiteParams.minInertiaRatio = 0.4f;

    // 6. Blob 检测器参数 - 黑色圆点检测（用于反转图像后）
    cv::SimpleBlobDetector::Params blackParams;
    blackParams.filterByColor = false;
    blackParams.minThreshold = 20;
    blackParams.maxThreshold = 220;
    blackParams.thresholdStep = 10;
    blackParams.filterByArea = true;
    blackParams.minArea = 30;
    blackParams.maxArea = 15000;
    blackParams.minDistBetweenBlobs = 20;
    blackParams.filterByCircularity = true;
    blackParams.minCircularity = 0.6f;
    blackParams.filterByConvexity = true;
    blackParams.minConvexity = 0.7f;
    blackParams.filterByInertia = true;
    blackParams.minInertiaRatio = 0.4f;

    std::vector<std::vector<cv::Point2f>> cornersAll;
    cv::Size imageSize;   // 记录第一张图片的尺寸

    //存储检测成功的图片名称、图片和路径
    QStringList detectedNames;
    QStringList detectedPaths;
    QList<QPixmap> detectedImages;
    QStringList successSubDirNames;

    if constexpr (kPerfDiag) {
        qDebug() << "[性能] 收集图片路径耗时:" << tCollectPaths << "ms" << "图片数:" << imagePaths.size();
    }

    std::vector<CameraDetectResult> allResults(imagePaths.size());

    // Phase 1: 串行处理直到第一张成功（锁定标定板类型）
    int firstSuccessIdx = -1;
    for (int i = 0; i < imagePaths.size(); ++i) {
        progress.setValue(i + 1);
        progress.setLabelText(QString("正在检测圆心... (%1/%2)").arg(i + 1).arg(imagePaths.size()));
        QCoreApplication::processEvents();
        if (progress.wasCanceled()) {
            QMessageBox::information(parentWidget, "提示", "标定已取消");
            return -1;
        }

        allResults[i] = detectCameraCalibImage(imagePaths[i], i, imageSize,
            detectedMode, patternSizeSym, patternSizeAsym, activePatternSize,
            whiteParams, blackParams);

        if (detectedMode == 0 && allResults[i].found) {
            detectedMode = allResults[i].detectedMode;
            activePatternSize = allResults[i].patternSize;
            activeObjectPoint = (detectedMode == 2) ? objPointAsym : objPointSym;
            patternSize = activePatternSize;
            imageSize = allResults[i].imgOriginal.size();
            firstSuccessIdx = i;
            qDebug() << "检测模式锁定为:"
                     << (detectedMode == 1 ? "对称圆点板" : "非对称圆点板")
                     << "角点数:" << allResults[i].corners.size();
        }

        if (detectedMode != 0)
            break;
    }

    // Phase 2: 并行处理剩余图片（固定模式）
    if (detectedMode != 0 && firstSuccessIdx < (int)imagePaths.size() - 1) {
        std::vector<std::future<CameraDetectResult>> futures;
        for (int i = firstSuccessIdx + 1; i < imagePaths.size(); ++i) {
            futures.push_back(std::async(std::launch::async, detectCameraCalibImage,
                imagePaths[i], i, imageSize, detectedMode,
                patternSizeSym, patternSizeAsym, activePatternSize,
                std::cref(whiteParams), std::cref(blackParams)));
        }

        for (auto& f : futures) {
            CameraDetectResult r = f.get();
            allResults[r.imageIndex] = std::move(r);
        }
    }

    // Phase 3: 按原始顺序收集结果并生成预览
    for (int i = 0; i < imagePaths.size(); ++i) {
        const CameraDetectResult& r = allResults[i];
        if (!r.found) {
            qWarning() << "圆心检测失败:" << imagePaths[i];
            continue;
        }

        tReadImages += r.readMs;
        tPreprocess += r.preprocessMs;
        tFindCircles += r.detectMs;

        cornersAll.push_back(r.corners);

        QElapsedTimer previewTimer;
        previewTimer.start();

        cv::Mat img_color;
        cv::cvtColor(r.imgOriginal, img_color, cv::COLOR_GRAY2BGR);
        cv::drawChessboardCorners(img_color, r.patternSize, r.corners, true);

        QImage qimg(img_color.data, img_color.cols, img_color.rows,
                    img_color.step, QImage::Format_RGB888);
        QPixmap pix = QPixmap::fromImage(qimg.rgbSwapped());

        detectedNames.append(r.subDirName);
        detectedPaths.append(r.subDirPath);
        detectedImages.append(pix);
        successSubDirNames.append(r.subDirName);
        tPreviewGen += previewTimer.elapsed();

        if constexpr (kPerfDiag) {
            qDebug() << "[性能] 图片" << i << "读图:" << r.readMs << "ms"
                     << "预处理:" << r.preprocessMs << "ms"
                     << "圆检测:" << r.detectMs << "ms";
        }
        qDebug() << "成功检测到" << r.corners.size() << "个圆点";
    }

    progress.setValue(imagePaths.size());
    QCoreApplication::processEvents();

    qDebug() << "=== 检测完成，总角点组数:" << cornersAll.size() << "===";

    if (cornersAll.empty()) {
        QMessageBox::critical(parentWidget, "错误", "没有成功检测到任何图片的圆心！");
        return -1;
    }

    // 关闭圆心检测进度条，开启内参标定进度条
    progress.close();
    QCoreApplication::processEvents();

    QProgressDialog progress2("正在计算相机内参...", "取消", 0, 100, parentWidget);
    progress2.setWindowTitle("相机标定 - 内参求解");
    progress2.setWindowModality(Qt::WindowModal);
    progress2.setMinimumDuration(0);
    UiHelpers::fixProgressDialogPalette(progress2);
    progress2.setValue(5);
    progress2.setLabelText("正在执行相机内参求解...");
    QCoreApplication::processEvents();
    if (progress2.wasCanceled()) {
        QMessageBox::information(parentWidget, "提示", "标定已取消");
        return -1;
    }

    cv::Mat cameraMatrix, distCoeffs;
    std::vector<cv::Mat> rvecs, tvecs;
    std::vector<std::vector<cv::Point3f>> objectPoints(cornersAll.size(), activeObjectPoint);

    QElapsedTimer calibTimer;
    calibTimer.start();
    double rms = -1;
    try {
        rms = cv::calibrateCamera(objectPoints, cornersAll,
                                         imageSize, cameraMatrix, distCoeffs,
                                         rvecs, tvecs);
    } catch (const cv::Exception& e) {
        QMessageBox::critical(parentWidget, "标定失败",
            QString("calibrateCamera 异常:\n%1\n\n请检查:\n1. 标定板类型(rows/cols)是否与实际一致\n2. 图像是否清晰\n3. 检测到的角点数是否正确")
            .arg(QString::fromStdString(e.what())));
        emit logMessage(QString("calibrateCamera异常: %1").arg(QString::fromStdString(e.what())));
        return -1;
    }
    if constexpr (kPerfDiag) {
        qDebug() << "[性能] calibrateCamera耗时:" << calibTimer.elapsed() << "ms";
    }

    progress2.setValue(70);
    progress2.setLabelText("正在计算重投影误差...");
    QCoreApplication::processEvents();

    qDebug() << "重投影误差:" << rms;
    emit logMessage(QString("标定完成，重投影误差: %1").arg(rms));

    QElapsedTimer reprojTimer;
    reprojTimer.start();
    QList<double> perImageErrors;
    for (size_t i = 0; i < cornersAll.size(); ++i) {
        std::vector<cv::Point2f> projectedPoints;
        cv::projectPoints(objectPoints[i], rvecs[i], tvecs[i],
                          cameraMatrix, distCoeffs, projectedPoints);
        double totalError = 0;
        for (size_t j = 0; j < cornersAll[i].size(); ++j) {
            totalError += cv::norm(cornersAll[i][j] - projectedPoints[j]);
        }
        perImageErrors.append(totalError / cornersAll[i].size());
        int progressValue = 70 + static_cast<int>((i + 1) * 20 / (cornersAll.empty() ? 1 : cornersAll.size()));
        progress2.setValue(progressValue);
        QCoreApplication::processEvents();
    }
    if constexpr (kPerfDiag) {
        qDebug() << "[性能] 重投影误差计算耗时:" << reprojTimer.elapsed() << "ms";
    }

    progress2.setValue(92);
    progress2.setLabelText("正在保存标定结果...");
    QCoreApplication::processEvents();

    // 9. 保存标定结果到 XML 文件
    QString savePath = imageFolder + "/camera_calib.xml";
    qDebug() << "尝试保存标定结果到:" << savePath;

    cv::FileStorage fs(savePath.toStdString(), cv::FileStorage::WRITE);
    if (fs.isOpened()) {
        fs << "cameraMatrix" << cameraMatrix;
        fs << "distCoeffs" << distCoeffs;
        fs << "imageSize" << cv::Vec2i(imageSize.width, imageSize.height);
        fs << "rms" << rms;
        fs << "boardType" << (detectedMode == 2 ? "asymmetric" : "symmetric");
        fs << "boardRows" << config.rows;
        fs << "boardCols" << config.cols;
        fs << "boardSquareSize" << config.squareSize;
        fs << "successSubDirs" << "[";
        for (const QString& name : successSubDirNames) {
            fs << name.toStdString();
        }
        fs << "]";
        //保存角点
        fs << "cameraImagePoints" << "[";
        for (const auto& corners : cornersAll) {
            fs << corners;
        }
        fs << "]";
        fs << "perImageReprojectErrors" << "[";
        for (double e : perImageErrors) fs << e;
        fs << "]";
        fs.release();
        qDebug() << "文件保存成功！";
        emit logMessage("标定结果已保存至: " + savePath);
    } else {
        qDebug() << "文件保存失败！无法打开文件存储。";
        QMessageBox::critical(parentWidget, "错误", "无法保存标定结果！");
        return -1;
    }

    QFileInfo fileInfo(savePath);
    if (fileInfo.exists()) {
        qDebug() << "文件已创建，大小:" << fileInfo.size() << "字节";
        if (fileInfo.size() == 0) {
            qDebug() << "警告：文件大小为0，写入可能失败！";
        } else {
            qDebug() << "文件内容有效。";
        }
    } else {
        qDebug() << "错误：文件未创建！";
    }

    progress2.setValue(100);
    progress2.setLabelText("相机标定完成！");
    QCoreApplication::processEvents();

    emit calibComplete(rms, perImageErrors, successSubDirNames);

    // 发射预览信号（仅当有成功检测的图片时）
    if (!detectedImages.isEmpty()) {
        emit previewImages(detectedNames, detectedPaths, detectedImages);
    }

    if constexpr (kPerfDiag) {
        qDebug() << "[性能] 相机标定总耗时:" << totalTimer.elapsed() << "ms"
                 << "读图:" << tReadImages << "ms"
                 << "预处理:" << tPreprocess << "ms"
                 << "圆检测:" << tFindCircles << "ms"
                 << "预览生成:" << tPreviewGen << "ms"
                 << "calibrateCamera:" << calibTimer.elapsed() << "ms"
                 << "重投影误差:" << reprojTimer.elapsed() << "ms"
                 << "RMS:" << rms;
    }

    return 0;
}
