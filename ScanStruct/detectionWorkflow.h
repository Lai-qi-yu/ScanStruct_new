#ifndef DETECTIONWORKFLOW_H
#define DETECTIONWORKFLOW_H

#include <QString>
#include <QImage>
#include <opencv2/opencv.hpp>
#include <vector>
#include <functional>

#include "reconstructionPipeline.h"
#include "boltDetection.h"

struct DetectionCircleResult {
    bool found = false;
    cv::Point2f center;
    float radius = 0.0f;
};

struct DetectionSubResult {
    bool ok = false;
    BoltDetectionResult boltResult;
    DetectionCircleResult circle;
    std::vector<cv::Point3f> topInlierPoints;
    std::vector<cv::Point3f> baseInlierPoints;
    std::vector<cv::Vec3f> displayColors;
};

struct DetectionWorkflowResult {
    bool ok = false;
    QString error;
    cv::Mat pointCloudMap;
    std::vector<DetectionSubResult> verticalityResults;
    std::vector<DetectionSubResult> heightDiffResults;
    std::vector<cv::Point3f> allDisplayPoints;
    std::vector<cv::Vec3f> allDisplayColors;
};

struct DetectionRingParams {
    int innerTop = 15;
    int outerTop = 27;
    int ringBase = 40;
    int expandRadius = 40;
    int heightBaseRadius = 80;
};

struct DetectionWorkflowInput {
    CalibrationData calib;
    QString imageFolder;
    ReconstructionParams reconstructionParams;
    BoltDetectionParams detectionParams;

    bool doVerticality = false;
    bool doHeightDiff = false;
    std::vector<DetectionCircleResult> verticalityCircles;
    std::vector<DetectionCircleResult> heightDiffCircles;
    DetectionRingParams ringParams;
};

using DetectionProgressCallback = std::function<void(int percent, const QString &msg)>;

class DetectionWorkflow
{
public:
    static DetectionWorkflowResult execute(const DetectionWorkflowInput &input,
                                            DetectionProgressCallback progress = nullptr);
    static DetectionWorkflowResult executeFromMap(
        const cv::Mat &pointCloudMap,
        const QImage &whiteImage,
        const DetectionWorkflowInput &input,
        DetectionProgressCallback progress = nullptr);

private:
    static cv::Rect deriveBoundingRect(const cv::Point2f &center, float radius,
                                        int extraMargin, const cv::Size &imgSize);
    static cv::Mat createRoiMask(const cv::Mat &referenceMask, const cv::Rect &roi);
    static std::vector<cv::Point3f> pointsFromMap(const cv::Mat &pointCloudMap, const cv::Mat &mask);
    static cv::Mat buildCircularMaskFromCenter(const cv::Mat &baseMask, const cv::Point2f &center, float radius,
                                                int innerOffset, int outerOffset);
    static cv::Mat buildOutsideCircleMask(const cv::Mat &baseMask, const cv::Point2f &center, int radius);
    static cv::Mat buildInsideCircleMask(const cv::Mat &baseMask, const cv::Point2f &center, float radius);
    static void appendPoints(std::vector<cv::Point3f> &points,
                              std::vector<cv::Vec3f> &colors,
                              const std::vector<cv::Point3f> &source,
                              const cv::Vec3f &color);
};

#endif
