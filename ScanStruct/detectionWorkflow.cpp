#include "detectionWorkflow.h"

#include <QElapsedTimer>
#include <QFileInfo>
#include <QImage>
#include <QDebug>
#include <algorithm>
#include <opencv2/imgproc.hpp>

cv::Rect DetectionWorkflow::deriveBoundingRect(const cv::Point2f &center, float radius,
                                                 int extraMargin, const cv::Size &imgSize)
{
    const int margin = 50;
    int half = cvRound(radius + extraMargin + margin);
    int cx = cvRound(center.x);
    int cy = cvRound(center.y);
    int x1 = std::max(0, cx - half);
    int y1 = std::max(0, cy - half);
    int x2 = std::min(imgSize.width, cx + half);
    int y2 = std::min(imgSize.height, cy + half);
    return cv::Rect(x1, y1, x2 - x1, y2 - y1);
}

DetectionWorkflowResult DetectionWorkflow::execute(const DetectionWorkflowInput &input,
                                                    DetectionProgressCallback progress)
{
    DetectionWorkflowResult result;

    if (!input.doVerticality && !input.doHeightDiff) {
        result.error = QString::fromUtf8("请至少勾选一项检测");
        return result;
    }
    if (input.doVerticality && input.verticalityCircles.empty()) {
        result.error = QString::fromUtf8("请先点选垂直度圆");
        return result;
    }
    if (input.doHeightDiff && input.heightDiffCircles.empty()) {
        result.error = QString::fromUtf8("请先点选高度差圆");
        return result;
    }

    QString whiteImagePath = QString("%1/%2.bmp")
        .arg(input.imageFolder)
        .arg(24, 2, 10, QChar('0'));
    QImage whiteImage(whiteImagePath);
    if (whiteImage.isNull()) {
        result.error = QString::fromUtf8("无法读取白光图 %1").arg(whiteImagePath);
        return result;
    }

    cv::Size fullImgSize(whiteImage.width(), whiteImage.height());
    const auto &rp = input.ringParams;

    QElapsedTimer preloadTimer;
    preloadTimer.start();
    std::vector<cv::Mat> fullImages;
    fullImages.reserve(24);
    for (int i = 0; i < 24; ++i) {
        QString path = QString("%1/%2.bmp").arg(input.imageFolder).arg(i, 2, 10, QChar('0'));
        fullImages.push_back(cv::imread(path.toStdString(), cv::IMREAD_GRAYSCALE));
    }
    qDebug() << "[性能] 预加载24张图耗时:" << preloadTimer.elapsed() << "ms";

    if (progress) progress(0, QString::fromUtf8("正在检测..."));

    if (input.doVerticality) {
        const int total = static_cast<int>(input.verticalityCircles.size());
        for (int i = 0; i < total; ++i) {
            if (progress) progress(1 + i * 44 / total, QString::fromUtf8("垂直度圆 %1/%2...").arg(i + 1).arg(total));

            const DetectionCircleResult &circle = input.verticalityCircles[i];

            cv::Rect vRoi = deriveBoundingRect(circle.center, circle.radius, rp.ringBase, fullImgSize);
            cv::Point2f localCenter(circle.center.x - vRoi.x, circle.center.y - vRoi.y);

            ReconstructionParams vParams = input.reconstructionParams;
            vParams.cropRect = vRoi;
            vParams.fullImageSize = fullImgSize;
            vParams.validMask = cv::Mat();
            vParams.preloadedImages = &fullImages;

            ReconstructionResult vRecon = ReconstructionPipeline::reconstruct(
                input.calib, input.imageFolder, vParams, false,
                [&](int pct, const QString &msg) {
                    if (progress) progress(1 + i * 44 / total + pct * 40 / (100 * total), msg);
                });

            if (!vRecon.ok) {
                result.error = QString::fromUtf8("垂直度圆 %1 区域重建失败：%2").arg(i + 1).arg(vRecon.error);
                return result;
            }

            cv::Mat vMask = cv::Mat(vRoi.size(), CV_8UC1, cv::Scalar(255));
            cv::Mat topMask = buildCircularMaskFromCenter(vMask, localCenter, circle.radius,
                                                           rp.innerTop, rp.outerTop);
            cv::Mat baseMask = buildOutsideCircleMask(vMask, localCenter,
                                                       cvRound(circle.radius + rp.outerTop));

            BoltDetectionInput detInput;
            detInput.topPlanePoints = pointsFromMap(vRecon.pointCloudMap, topMask);
            detInput.basePlanePoints = pointsFromMap(vRecon.pointCloudMap, baseMask);
            detInput.heightMeasurePoints = {};

            BoltDetectionResult boltResult = BoltDetection::detect(detInput, input.detectionParams);

            DetectionSubResult sub;
            sub.ok = boltResult.ok;
            sub.boltResult = boltResult;
            sub.circle = circle;
            sub.topInlierPoints = boltResult.topInlierPoints;
            sub.baseInlierPoints = boltResult.baseInlierPoints;
            result.verticalityResults.push_back(sub);

            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.topInlierPoints, cv::Vec3f(0.1f, 0.45f, 1.0f));
            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.baseInlierPoints, cv::Vec3f(0.0f, 0.9f, 0.9f));
        }
    }

    if (input.doHeightDiff) {
        const int total = static_cast<int>(input.heightDiffCircles.size());
        const int basePct = input.doVerticality ? 50 : 1;
        for (int i = 0; i < total; ++i) {
            if (progress) progress(basePct + i * 44 / total, QString::fromUtf8("高度差圆 %1/%2...").arg(i + 1).arg(total));

            DetectionCircleResult circle = input.heightDiffCircles[i];
            const float r = circle.radius;
            const int R1 = rp.expandRadius;
            const int R2 = rp.heightBaseRadius;

            cv::Rect hRoi = deriveBoundingRect(circle.center, r, R2, fullImgSize);
            cv::Point2f localCenter(circle.center.x - hRoi.x, circle.center.y - hRoi.y);

            ReconstructionParams hParams = input.reconstructionParams;
            hParams.cropRect = hRoi;
            hParams.fullImageSize = fullImgSize;
            hParams.validMask = cv::Mat();
            hParams.preloadedImages = &fullImages;

            ReconstructionResult hRecon = ReconstructionPipeline::reconstruct(
                input.calib, input.imageFolder, hParams, false,
                [&](int pct, const QString &msg) {
                    if (progress) progress(basePct + i * 44 / total + pct * 40 / (100 * total), msg);
                });

            if (!hRecon.ok) {
                result.error = QString::fromUtf8("高度差圆 %1 区域重建失败：%2").arg(i + 1).arg(hRecon.error);
                return result;
            }

            cv::Mat hMask = cv::Mat(hRoi.size(), CV_8UC1, cv::Scalar(255));
            cv::Mat topMask = buildCircularMaskFromCenter(hMask, localCenter, r, 0, R1);
            cv::Mat baseMask = buildCircularMaskFromCenter(hMask, localCenter, r, R1, R2);

            BoltDetectionInput detInput;
            detInput.topPlanePoints = pointsFromMap(hRecon.pointCloudMap, topMask);
            detInput.basePlanePoints = pointsFromMap(hRecon.pointCloudMap, baseMask);
            detInput.heightMeasurePoints = pointsFromMap(hRecon.pointCloudMap, topMask);

            BoltDetectionResult boltResult = BoltDetection::detect(detInput, input.detectionParams);

            DetectionSubResult sub;
            sub.ok = boltResult.ok;
            sub.boltResult = boltResult;
            sub.circle = circle;
            result.heightDiffResults.push_back(sub);

            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.topInlierPoints, cv::Vec3f(1.0f, 0.55f, 0.0f));
            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.baseInlierPoints, cv::Vec3f(1.0f, 0.15f, 0.1f));
        }
    }

    if (progress) progress(95, QString::fromUtf8("检测完成"));

    result.ok = true;
    return result;
}

DetectionWorkflowResult DetectionWorkflow::executeFromMap(
    const cv::Mat &pointCloudMap,
    const QImage &whiteImage,
    const DetectionWorkflowInput &input,
    DetectionProgressCallback progress)
{
    DetectionWorkflowResult result;

    if (!input.doVerticality && !input.doHeightDiff) {
        result.error = QString::fromUtf8("请至少勾选一项检测");
        return result;
    }
    if (input.doVerticality && input.verticalityCircles.empty()) {
        result.error = QString::fromUtf8("请先点选垂直度圆");
        return result;
    }
    if (input.doHeightDiff && input.heightDiffCircles.empty()) {
        result.error = QString::fromUtf8("请先点选高度差圆");
        return result;
    }

    if (whiteImage.isNull()) {
        result.error = QString::fromUtf8("白光图为空");
        return result;
    }
    if (pointCloudMap.empty()) {
        result.error = QString::fromUtf8("点云图为空");
        return result;
    }

    cv::Mat whiteGray;
    {
        QImage grayImg = whiteImage.convertToFormat(QImage::Format_Grayscale8);
        whiteGray = cv::Mat(grayImg.height(), grayImg.width(), CV_8UC1,
                            (void*)grayImg.bits(), grayImg.bytesPerLine()).clone();
    }

    cv::Size imgSize(whiteGray.cols, whiteGray.rows);
    const auto &rp = input.ringParams;

    result.pointCloudMap = pointCloudMap.clone();

    if (progress) progress(0, QString::fromUtf8("正在检测..."));

    if (input.doVerticality) {
        const int total = static_cast<int>(input.verticalityCircles.size());
        for (int i = 0; i < total; ++i) {
            if (progress) progress(i * 40 / total, QString::fromUtf8("垂直度圆 %1/%2...").arg(i + 1).arg(total));

            const DetectionCircleResult &circle = input.verticalityCircles[i];

            cv::Rect vDerived = deriveBoundingRect(circle.center, circle.radius, rp.ringBase, imgSize);
            cv::Mat vMask = createRoiMask(whiteGray, vDerived);

            cv::Mat topMask = buildCircularMaskFromCenter(vMask, circle.center, circle.radius,
                                                           rp.innerTop, rp.outerTop);
            cv::Mat baseMask = buildOutsideCircleMask(vMask, circle.center,
                                                       cvRound(circle.radius + rp.outerTop));

            BoltDetectionInput detInput;
            detInput.topPlanePoints = pointsFromMap(result.pointCloudMap, topMask);
            detInput.basePlanePoints = pointsFromMap(result.pointCloudMap, baseMask);
            detInput.heightMeasurePoints = {};

            BoltDetectionResult boltResult = BoltDetection::detect(detInput, input.detectionParams);

            DetectionSubResult sub;
            sub.ok = boltResult.ok;
            sub.boltResult = boltResult;
            sub.circle = circle;
            result.verticalityResults.push_back(sub);

            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.topInlierPoints, cv::Vec3f(0.1f, 0.45f, 1.0f));
            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.baseInlierPoints, cv::Vec3f(0.0f, 0.9f, 0.9f));
        }
    }

    if (input.doHeightDiff) {
        const int total = static_cast<int>(input.heightDiffCircles.size());
        const int basePct = input.doVerticality ? 50 : 0;
        for (int i = 0; i < total; ++i) {
            if (progress) progress(basePct + i * 40 / total, QString::fromUtf8("高度差圆 %1/%2...").arg(i + 1).arg(total));

            DetectionCircleResult circle = input.heightDiffCircles[i];
            const float r = circle.radius;
            const int R1 = rp.expandRadius;
            const int R2 = rp.heightBaseRadius;

            cv::Rect hDerived = deriveBoundingRect(circle.center, r, R2, imgSize);
            cv::Mat hMask = createRoiMask(whiteGray, hDerived);

            cv::Mat topMask = buildCircularMaskFromCenter(hMask, circle.center, r, 0, R1);
            cv::Mat baseMask = buildCircularMaskFromCenter(hMask, circle.center, r, R1, R2);

            BoltDetectionInput detInput;
            detInput.topPlanePoints = pointsFromMap(result.pointCloudMap, topMask);
            detInput.basePlanePoints = pointsFromMap(result.pointCloudMap, baseMask);
            detInput.heightMeasurePoints = pointsFromMap(result.pointCloudMap, topMask);

            BoltDetectionResult boltResult = BoltDetection::detect(detInput, input.detectionParams);

            DetectionSubResult sub;
            sub.ok = boltResult.ok;
            sub.boltResult = boltResult;
            sub.circle = circle;
            result.heightDiffResults.push_back(sub);

            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.topInlierPoints, cv::Vec3f(1.0f, 0.55f, 0.0f));
            appendPoints(result.allDisplayPoints, result.allDisplayColors,
                         boltResult.baseInlierPoints, cv::Vec3f(1.0f, 0.15f, 0.1f));
        }
    }

    if (progress) progress(95, QString::fromUtf8("检测完成"));

    result.ok = true;
    return result;
}

cv::Mat DetectionWorkflow::createRoiMask(const cv::Mat &referenceMask, const cv::Rect &roi)
{
    cv::Mat mask = cv::Mat::zeros(referenceMask.size(), CV_8UC1);
    cv::Rect rect = roi & cv::Rect(0, 0, mask.cols, mask.rows);
    if (rect.empty()) return mask;
    mask(rect) = 255;
    return mask;
}

std::vector<cv::Point3f> DetectionWorkflow::pointsFromMap(const cv::Mat &pointCloudMap, const cv::Mat &mask)
{
    std::vector<cv::Point3f> points;
    if (pointCloudMap.empty() || mask.empty()) return points;

    for (int y = 0; y < pointCloudMap.rows; ++y) {
        const cv::Vec3f *pcRow = pointCloudMap.ptr<cv::Vec3f>(y);
        const uchar *maskRow = mask.ptr<uchar>(y);
        for (int x = 0; x < pointCloudMap.cols; ++x) {
            if (maskRow[x] == 0) continue;
            const cv::Vec3f &v = pcRow[x];
            if (std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2])) {
                points.emplace_back(v[0], v[1], v[2]);
            }
        }
    }
    return points;
}

cv::Mat DetectionWorkflow::buildCircularMaskFromCenter(const cv::Mat &baseMask, const cv::Point2f &center, float radius,
                                                         int innerOffset, int outerOffset)
{
    if (baseMask.empty()) return cv::Mat();

    const cv::Point cvCenter(cvRound(center.x), cvRound(center.y));
    const int innerRadius = std::max(0, cvRound(radius + innerOffset));
    const int outerRadius = std::max(innerRadius + 1, cvRound(radius + outerOffset));

    cv::Mat outer = cv::Mat::zeros(baseMask.size(), CV_8UC1);
    cv::circle(outer, cvCenter, outerRadius, cv::Scalar(255), cv::FILLED);

    cv::Mat result = cv::Mat::zeros(baseMask.size(), CV_8UC1);
    if (innerRadius <= 0) {
        cv::bitwise_and(outer, baseMask, result);
        return result;
    }

    cv::Mat inner = cv::Mat::zeros(baseMask.size(), CV_8UC1);
    cv::circle(inner, cvCenter, innerRadius, cv::Scalar(255), cv::FILLED);
    cv::bitwise_xor(outer, inner, result);
    cv::bitwise_and(result, baseMask, result);
    return result;
}

cv::Mat DetectionWorkflow::buildOutsideCircleMask(const cv::Mat &baseMask, const cv::Point2f &center, int radius)
{
    if (baseMask.empty()) return cv::Mat();

    const cv::Point cvCenter(cvRound(center.x), cvRound(center.y));

    cv::Mat allWhite = cv::Mat::ones(baseMask.size(), CV_8UC1) * 255;
    cv::circle(allWhite, cvCenter, radius, cv::Scalar(0), cv::FILLED);

    cv::Mat result;
    cv::bitwise_and(allWhite, baseMask, result);
    return result;
}

cv::Mat DetectionWorkflow::buildInsideCircleMask(const cv::Mat &baseMask, const cv::Point2f &center, float radius)
{
    if (baseMask.empty()) return cv::Mat();

    const cv::Point cvCenter(cvRound(center.x), cvRound(center.y));
    const int r = cvRound(radius);

    cv::Mat insideMask = cv::Mat::zeros(baseMask.size(), CV_8UC1);
    cv::circle(insideMask, cvCenter, r, cv::Scalar(255), cv::FILLED);

    cv::Mat result;
    cv::bitwise_and(insideMask, baseMask, result);
    return result;
}

void DetectionWorkflow::appendPoints(std::vector<cv::Point3f> &points,
                                      std::vector<cv::Vec3f> &colors,
                                      const std::vector<cv::Point3f> &source,
                                      const cv::Vec3f &color)
{
    points.insert(points.end(), source.begin(), source.end());
    colors.insert(colors.end(), source.size(), color);
}
